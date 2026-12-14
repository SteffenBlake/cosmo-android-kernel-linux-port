// SPDX-License-Identifier: GPL-2.0-or-later
/* Novatek NT36xxx protocol: Copyright (C) 2010 - 2017 Novatek, Inc. */
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <drm/drm_panel.h>

#include "nt36xxx-memory-map.h"

#define NVT_FIRMWARE_ADDRESS 0x01
#define NVT_CONTACTS 10
#define NVT_PACKET_SIZE 65
#define NVT_FIRMWARE_INFO 0x78
#define NVT_RESET_STATUS 0x60
#define NVT_HOST_COMMAND 0x50

struct nvt_touchscreen {
	struct i2c_client *hardware;
	struct i2c_client *firmware;
	struct input_dev *input;
	struct gpio_desc *reset;
	struct touchscreen_properties properties;
	struct mutex lock;
	u32 event_address;
	u16 width;
	u16 height;
};

static int nvt_write(struct i2c_client *client, const u8 *data, size_t length)
{
	int transferred = i2c_master_send(client, data, length);

	if (transferred < 0)
		return transferred;
	return transferred == length ? 0 : -EIO;
}

static int nvt_read(struct i2c_client *client, u8 offset, u8 *data, size_t length)
{
	struct i2c_msg messages[] = {
		{ .addr = client->addr, .len = 1, .buf = &offset },
		{ .addr = client->addr, .flags = I2C_M_RD, .len = length, .buf = data },
	};
	int transferred = i2c_transfer(client->adapter, messages, ARRAY_SIZE(messages));

	if (transferred < 0)
		return transferred;
	return transferred == ARRAY_SIZE(messages) ? 0 : -EIO;
}

static int nvt_select_page(struct nvt_touchscreen *touch, u32 address)
{
	u8 command[] = { 0xff, address >> 16, address >> 8 };

	return nvt_write(touch->firmware, command, sizeof(command));
}

static int nvt_reset_controller(struct nvt_touchscreen *touch, u8 operation)
{
	u8 command[] = { 0x00, operation };
	int error = nvt_write(touch->hardware, command, sizeof(command));

	msleep(operation == 0x69 ? 35 : 15);
	return error;
}

static bool nvt_identity_matches(const struct nvt_ts_trim_id_table *identity, const u8 *chip_id)
{
	unsigned int index;

	for (index = 0; index < NVT_ID_BYTE_MAX; index++) {
		if (identity->mask[index] && identity->id[index] != chip_id[index])
			return false;
	}
	return true;
}

static int nvt_read_controller_identity(struct nvt_touchscreen *touch)
{
	u8 unlock[] = { 0x00, 0x35 };
	u8 chip_id[NVT_ID_BYTE_MAX];
	unsigned int index;
	int error;

	error = nvt_reset_controller(touch, 0x69);
	if (error)
		return error;
	error = nvt_reset_controller(touch, 0xa5);
	if (error)
		return error;
	error = nvt_write(touch->hardware, unlock, sizeof(unlock));
	if (error)
		return error;
	msleep(10);
	error = nvt_select_page(touch, 0x1f600);
	if (error)
		return error;
	error = nvt_read(touch->firmware, 0x4e, chip_id, sizeof(chip_id));
	if (error)
		return error;
	for (index = 0; index < ARRAY_SIZE(trim_id_table); index++) {
		if (!nvt_identity_matches(&trim_id_table[index], chip_id))
			continue;
		touch->event_address = trim_id_table[index].mmap->EVENT_BUF_ADDR;
		return 0;
	}
	return -ENODEV;
}

static int nvt_identify_controller(struct nvt_touchscreen *touch)
{
	unsigned int attempt;
	int error = -ENODEV;

	for (attempt = 0; attempt < 5; attempt++) {
		error = nvt_read_controller_identity(touch);
		if (!error)
			return 0;
		msleep(20);
	}
	return error;
}

static int nvt_start_controller(struct nvt_touchscreen *touch)
{
	u8 status;
	unsigned int attempt;
	int error;

	error = nvt_reset_controller(touch, 0x69);
	if (error)
		return error;
	error = nvt_select_page(touch, touch->event_address);
	if (error)
		return error;
	for (attempt = 0; attempt < 100; attempt++) {
		error = nvt_read(touch->firmware, NVT_RESET_STATUS, &status, sizeof(status));
		if (error)
			return error;
		if (status >= 0xa1 && status < 0xff)
			return 0;
		msleep(10);
	}
	return -ETIMEDOUT;
}

static int nvt_read_dimensions(struct nvt_touchscreen *touch)
{
	u8 info[16];
	int error = nvt_read(touch->firmware, NVT_FIRMWARE_INFO, info, sizeof(info));

	if (error)
		return error;
	if ((unsigned int)info[0] + info[1] != 0xff)
		return -EBADMSG;
	touch->width = (info[4] << 8) | info[5];
	touch->height = (info[6] << 8) | info[7];
	if (!touch->width || !touch->height)
		return -EINVAL;
	return 0;
}

static void nvt_report_contact(struct nvt_touchscreen *touch, const u8 *packet, unsigned int index)
{
	const u8 *contact = packet + index * 6;
	unsigned int slot = contact[0] >> 3;
	unsigned int state = contact[0] & 7;
	unsigned int x = (contact[1] << 4) | (contact[3] >> 4);
	unsigned int y = (contact[2] << 4) | (contact[3] & 15);
	unsigned int pressure = contact[5];

	if (!slot || slot > NVT_CONTACTS || (state != 1 && state != 2))
		return;
	if (x >= touch->width || y >= touch->height)
		return;
	if (index < 2)
		pressure |= packet[62 + index] << 8;
	input_mt_slot(touch->input, slot - 1);
	input_mt_report_slot_state(touch->input, MT_TOOL_FINGER, true);
	touchscreen_report_pos(touch->input, &touch->properties, x, y, true);
	input_report_abs(touch->input, ABS_MT_TOUCH_MAJOR, max_t(unsigned int, contact[4], 1));
	input_report_abs(touch->input, ABS_MT_PRESSURE, clamp_val(pressure, 1, 1000));
}

static irqreturn_t nvt_handle_interrupt(int irq, void *data)
{
	struct nvt_touchscreen *touch = data;
	u8 packet[NVT_PACKET_SIZE];
	unsigned int index;
	int error;

	mutex_lock(&touch->lock);
	error = nvt_read(touch->firmware, 0, packet, sizeof(packet));
	if (error) {
		dev_err_ratelimited(&touch->hardware->dev, "Touch packet read failed: %d\n", error);
	} else {
		for (index = 0; index < NVT_CONTACTS; index++)
			nvt_report_contact(touch, packet, index);
	}
	input_mt_sync_frame(touch->input);
	input_sync(touch->input);
	mutex_unlock(&touch->lock);
	return IRQ_HANDLED;
}

static int nvt_link_display(struct device *dev)
{
	struct device_node *node = of_parse_phandle(dev->of_node, "panel", 0);
	struct drm_panel *panel;

	if (!node)
		return -EINVAL;
	panel = of_drm_find_panel(node);
	of_node_put(node);
	if (IS_ERR(panel))
		return PTR_ERR(panel);
	return device_link_add(dev, panel->dev, DL_FLAG_AUTOREMOVE_CONSUMER) ? 0 : -ENOMEM;
}

static int nvt_register_input(struct nvt_touchscreen *touch)
{
	struct input_dev *input;
	int error;

	input = devm_input_allocate_device(&touch->hardware->dev);
	if (!input)
		return -ENOMEM;
	touch->input = input;
	input->name = "Cosmo Novatek NT36xxx touchscreen";
	input->id.bustype = BUS_I2C;
	input_set_abs_params(input, ABS_MT_POSITION_X, 0, touch->width - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_POSITION_Y, 0, touch->height - 1, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_PRESSURE, 0, 1000, 0, 0);
	touchscreen_parse_properties(input, true, &touch->properties);
	error = input_mt_init_slots(input, NVT_CONTACTS, INPUT_MT_DIRECT | INPUT_MT_DROP_UNUSED);
	if (error)
		return error;
	return input_register_device(input);
}

static int nvt_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nvt_touchscreen *touch;
	int error;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	error = nvt_link_display(dev);
	if (error)
		return dev_err_probe(dev, error, "Display dependency unavailable\n");
	touch = devm_kzalloc(dev, sizeof(*touch), GFP_KERNEL);
	if (!touch)
		return -ENOMEM;
	touch->hardware = client;
	mutex_init(&touch->lock);
	i2c_set_clientdata(client, touch);
	touch->firmware = devm_i2c_new_dummy_device(dev, client->adapter, NVT_FIRMWARE_ADDRESS);
	if (IS_ERR(touch->firmware))
		return dev_err_probe(dev, PTR_ERR(touch->firmware), "Firmware address unavailable\n");
	touch->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(touch->reset))
		return dev_err_probe(dev, PTR_ERR(touch->reset), "Reset GPIO unavailable\n");
	msleep(5);
	gpiod_set_value_cansleep(touch->reset, 0);
	msleep(35);
	error = nvt_identify_controller(touch);
	if (error)
		return dev_err_probe(dev, error, "Controller identification failed\n");
	error = nvt_start_controller(touch);
	if (error)
		return dev_err_probe(dev, error, "Controller startup failed\n");
	error = nvt_read_dimensions(touch);
	if (error)
		return dev_err_probe(dev, error, "Firmware dimensions unavailable\n");
	error = nvt_register_input(touch);
	if (error)
		return error;
	return devm_request_threaded_irq(dev, client->irq, NULL, nvt_handle_interrupt,
					 IRQF_ONESHOT, dev_name(dev), touch);
}

static int nvt_suspend(struct device *dev)
{
	struct nvt_touchscreen *touch = dev_get_drvdata(dev);
	u8 command[] = { NVT_HOST_COMMAND, 0x11 };
	int error;

	disable_irq(touch->hardware->irq);
	mutex_lock(&touch->lock);
	error = nvt_write(touch->firmware, command, sizeof(command));
	input_mt_sync_frame(touch->input);
	input_sync(touch->input);
	mutex_unlock(&touch->lock);
	if (error)
		enable_irq(touch->hardware->irq);
	return error;
}

static int nvt_resume(struct device *dev)
{
	struct nvt_touchscreen *touch = dev_get_drvdata(dev);
	int error;

	mutex_lock(&touch->lock);
	error = nvt_start_controller(touch);
	mutex_unlock(&touch->lock);
	if (error)
		return error;
	enable_irq(touch->hardware->irq);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(nvt_pm_ops, nvt_suspend, nvt_resume);

static const struct of_device_id nvt_match[] = {
	{ .compatible = "planet,cosmocom-nt36xxx" },
	{ }
};
MODULE_DEVICE_TABLE(of, nvt_match);

static struct i2c_driver nvt_driver = {
	.driver = {
		.name = "planet-nt36xxx",
		.of_match_table = nvt_match,
		.pm = pm_sleep_ptr(&nvt_pm_ops),
	},
	.probe = nvt_probe,
};
module_i2c_driver(nvt_driver);

MODULE_DESCRIPTION("Cosmo Communicator Novatek NT36xxx touchscreen");
MODULE_LICENSE("GPL");

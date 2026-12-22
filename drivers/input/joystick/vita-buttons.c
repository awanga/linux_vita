// SPDX-License-Identifier: GPL-2.0
// Copyright (C) 2021 Sergi Granell

#include <linux/kernel.h>
#include <linux/device.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/types.h>
#include <linux/workqueue.h>
#include <linux/mfd/vita-syscon.h>

#define CTRL_UP		BIT(0)
#define CTRL_RIGHT	BIT(1)
#define CTRL_DOWN	BIT(2)
#define CTRL_LEFT	BIT(3)
#define CTRL_TRIANGLE	BIT(4)
#define CTRL_CIRCLE	BIT(5)
#define CTRL_CROSS	BIT(6)
#define CTRL_SQUARE	BIT(7)
#define CTRL_SELECT	BIT(8)
#define CTRL_LTRIGGER	BIT(9)
#define CTRL_RTRIGGER	BIT(10)
#define CTRL_START	BIT(11)
#define CTRL_PSBUTTON	BIT(12)
#define CTRL_POWER	BIT(14)
#define CTRL_VOLUP	BIT(16)
#define CTRL_VOLDOWN	BIT(17)
#define CTRL_HEADPHONE	BIT(27)

/*
 * The controller packet: four button bytes, then the four stick axes.  The
 * buttons and the volume keys are active low; the bits of the last byte
 * (headphone detect) are not.
 */
#define SYSCON_CMD_CTRL_READ		0x101
#define SYSCON_CTRL_READ_LEN		10
#define SYSCON_CTRL_BUTTONS_INVERT	0x00037fff

/*
 * Syscon samples the analog sticks only once asked to; until then the
 * controller packet reports them centred.  The value depends on the
 * Baryon firmware version.
 */
#define SYSCON_CMD_ANALOG_SAMPLING	0x180
#define ANALOG_SAMPLING_ON_OLD		1
#define ANALOG_SAMPLING_ON		3
#define ANALOG_SAMPLING_NEW_BARYON	0x90202

#define STICK_MAX	255
/* Jitter filtered as noise, and the band around the centre read as rest. */
#define STICK_FUZZ	2
#define STICK_FLAT	24

#define POLL_INTERVAL_MS	16

/*
 * The gamepad, and the console's system keys (power, volume) as their own
 * device, so that a client grabbing the gamepad does not take them.  One
 * syscon read feeds both, while either is open.
 */
struct vita_syscon_buttons {
	struct vita_syscon *syscon;
	struct device *dev;
	struct input_dev *pad;
	struct input_dev *keys;
	struct delayed_work poll;
	struct mutex lock;	/* guards users */
	unsigned int users;
};

static void vita_syscon_buttons_poll(struct work_struct *work)
{
	struct vita_syscon_buttons *b =
		container_of(to_delayed_work(work), struct vita_syscon_buttons, poll);
	u8 data[SYSCON_RX_HEADER_SIZE + SYSCON_CTRL_READ_LEN + 1];
	const u8 *rx = &data[SYSCON_RX_DATA];
	u32 buttons;
	int ret;

	ret = b->syscon->command_read(b->syscon, SYSCON_CMD_CTRL_READ, data, sizeof(data));
	if (ret < 0)
		goto again;

	buttons = (rx[0] | (rx[1] << 8) | (rx[2] << 16) | (rx[3] << 24)) ^
		  SYSCON_CTRL_BUTTONS_INVERT;

	input_report_abs(b->pad, ABS_X, rx[4]);
	input_report_abs(b->pad, ABS_Y, rx[5]);
	input_report_abs(b->pad, ABS_RX, rx[6]);
	input_report_abs(b->pad, ABS_RY, rx[7]);
	input_report_key(b->pad, BTN_DPAD_UP, buttons & CTRL_UP);
	input_report_key(b->pad, BTN_DPAD_DOWN, buttons & CTRL_DOWN);
	input_report_key(b->pad, BTN_DPAD_LEFT, buttons & CTRL_LEFT);
	input_report_key(b->pad, BTN_DPAD_RIGHT, buttons & CTRL_RIGHT);
	input_report_key(b->pad, BTN_X, buttons & CTRL_SQUARE);
	input_report_key(b->pad, BTN_A, buttons & CTRL_CROSS);
	input_report_key(b->pad, BTN_B, buttons & CTRL_CIRCLE);
	input_report_key(b->pad, BTN_Y, buttons & CTRL_TRIANGLE);
	input_report_key(b->pad, BTN_TL, buttons & CTRL_LTRIGGER);
	input_report_key(b->pad, BTN_TR, buttons & CTRL_RTRIGGER);
	input_report_key(b->pad, BTN_SELECT, buttons & CTRL_SELECT);
	input_report_key(b->pad, BTN_START, buttons & CTRL_START);
	input_report_key(b->pad, BTN_MODE, buttons & CTRL_PSBUTTON);
	input_sync(b->pad);

	input_report_key(b->keys, KEY_VOLUMEUP, buttons & CTRL_VOLUP);
	input_report_key(b->keys, KEY_VOLUMEDOWN, buttons & CTRL_VOLDOWN);
	input_report_key(b->keys, KEY_POWER, buttons & CTRL_POWER);
	input_sync(b->keys);
again:
	schedule_delayed_work(&b->poll, msecs_to_jiffies(POLL_INTERVAL_MS));
}

static int vita_syscon_buttons_open(struct input_dev *input)
{
	struct vita_syscon_buttons *b = input_get_drvdata(input);

	mutex_lock(&b->lock);
	if (b->users++ == 0)
		schedule_delayed_work(&b->poll, 0);
	mutex_unlock(&b->lock);
	return 0;
}

static void vita_syscon_buttons_close(struct input_dev *input)
{
	struct vita_syscon_buttons *b = input_get_drvdata(input);

	mutex_lock(&b->lock);
	if (--b->users == 0)
		cancel_delayed_work_sync(&b->poll);
	mutex_unlock(&b->lock);
}

static void vita_syscon_buttons_stop(void *data)
{
	struct vita_syscon_buttons *b = data;

	cancel_delayed_work_sync(&b->poll);
}

static struct input_dev *vita_syscon_buttons_input(struct vita_syscon_buttons *b,
						   const char *name, const char *phys)
{
	struct input_dev *idev = devm_input_allocate_device(b->dev);

	if (!idev)
		return NULL;
	input_set_drvdata(idev, b);
	idev->name = name;
	idev->phys = phys;
	idev->dev.parent = b->dev;
	idev->id.bustype = BUS_SPI;
	idev->open = vita_syscon_buttons_open;
	idev->close = vita_syscon_buttons_close;
	return idev;
}

static int vita_syscon_buttons_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct vita_syscon *syscon = dev_get_drvdata(dev->parent);
	struct vita_syscon_buttons *b;
	struct input_dev *pad, *keys;
	int err;

	b = devm_kzalloc(dev, sizeof(*b), GFP_KERNEL);
	if (!b)
		return -ENOMEM;

	b->syscon = syscon;
	b->dev = dev;
	mutex_init(&b->lock);
	INIT_DELAYED_WORK(&b->poll, vita_syscon_buttons_poll);
	/* Registered first, so it runs after both devices are gone. */
	err = devm_add_action_or_reset(dev, vita_syscon_buttons_stop, b);
	if (err)
		return err;

	pad = vita_syscon_buttons_input(b, "PlayStation Vita Buttons (Syscon)",
					"vita_syscon_buttons/input0");
	keys = vita_syscon_buttons_input(b, "PlayStation Vita System Keys (Syscon)",
					 "vita_syscon_buttons/input1");
	if (!pad || !keys)
		return -ENOMEM;
	b->pad = pad;
	b->keys = keys;

	input_set_abs_params(pad, ABS_X, 0, STICK_MAX, STICK_FUZZ, STICK_FLAT);
	input_set_abs_params(pad, ABS_Y, 0, STICK_MAX, STICK_FUZZ, STICK_FLAT);
	input_set_abs_params(pad, ABS_RX, 0, STICK_MAX, STICK_FUZZ, STICK_FLAT);
	input_set_abs_params(pad, ABS_RY, 0, STICK_MAX, STICK_FUZZ, STICK_FLAT);
	input_set_capability(pad, EV_KEY, BTN_DPAD_UP);
	input_set_capability(pad, EV_KEY, BTN_DPAD_DOWN);
	input_set_capability(pad, EV_KEY, BTN_DPAD_LEFT);
	input_set_capability(pad, EV_KEY, BTN_DPAD_RIGHT);
	input_set_capability(pad, EV_KEY, BTN_A);
	input_set_capability(pad, EV_KEY, BTN_B);
	input_set_capability(pad, EV_KEY, BTN_X);
	input_set_capability(pad, EV_KEY, BTN_Y);
	input_set_capability(pad, EV_KEY, BTN_TL);
	input_set_capability(pad, EV_KEY, BTN_TR);
	input_set_capability(pad, EV_KEY, BTN_SELECT);
	input_set_capability(pad, EV_KEY, BTN_START);
	input_set_capability(pad, EV_KEY, BTN_MODE);

	input_set_capability(keys, EV_KEY, KEY_VOLUMEUP);
	input_set_capability(keys, EV_KEY, KEY_VOLUMEDOWN);
	input_set_capability(keys, EV_KEY, KEY_POWER);

	/* One data byte: the command length counts it and the command. */
	err = syscon->short_command_write(syscon, SYSCON_CMD_ANALOG_SAMPLING,
					  syscon->baryon_version < ANALOG_SAMPLING_NEW_BARYON ?
					  ANALOG_SAMPLING_ON_OLD : ANALOG_SAMPLING_ON, 2);
	if (err < 0)
		dev_err(dev, "analog sampling not enabled (%d): the sticks stay centred\n",
			err);

	err = input_register_device(pad);
	if (err) {
		dev_err(dev, "failed to register the gamepad: %d\n", err);
		return err;
	}
	err = input_register_device(keys);
	if (err) {
		dev_err(dev, "failed to register the system keys: %d\n", err);
		return err;
	}

	return 0;
}

static const struct of_device_id vita_syscon_buttons_of_match[] = {
	{ .compatible = "sony,vita-syscon-buttons" },
	{ },
};
MODULE_DEVICE_TABLE(of, vita_syscon_buttons_of_match);

static struct platform_driver vita_syscon_buttons_driver = {
	.driver = {
		.name = "vita-syscon-buttons",
		.of_match_table = vita_syscon_buttons_of_match,
	},
	.probe = vita_syscon_buttons_probe,
};
module_platform_driver(vita_syscon_buttons_driver);

MODULE_AUTHOR("Sergi Granell");
MODULE_DESCRIPTION("PlayStation Vita buttons driver");
MODULE_LICENSE("GPL");

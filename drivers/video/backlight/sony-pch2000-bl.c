// SPDX-License-Identifier: GPL-2.0-only
/*
 * The backlight of the PlayStation Vita PCH-2000's LCD, on I2C
 *
 * Register 0x0e switches it on and off and register 0x05 sets its level.
 * Brightness steps 0 to 16 select the levels below; the level rises in
 * steps of at most 0x40, a frame apart, and falls at once.  As the
 * PSVitaAOSP kernel's display driver drives it, which has run only in an
 * emulator.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/property.h>

#define PCH2000_BL_LEVEL 0x05
#define PCH2000_BL_ON 0x0e
#define PCH2000_BL_RAMP 0x40

static const u8 pch2000_bl_levels[] = {
	0x1f, 0x25, 0x2b, 0x32, 0x3a, 0x43, 0x4d, 0x58, 0x64,
	0x72, 0x81, 0x93, 0xa6, 0xb6, 0xcb, 0xe3, 0xff,
};

struct pch2000_bl {
	struct i2c_client *client;
	unsigned int level; /* the level register's value, 0 while off */
};

static int pch2000_bl_set_level(struct pch2000_bl *bl, unsigned int target)
{
	struct i2c_client *client = bl->client;
	int ret;

	if (!target) {
		ret = i2c_smbus_write_byte_data(client, PCH2000_BL_LEVEL, 0);
		if (!ret && bl->level)
			ret = i2c_smbus_write_byte_data(client, PCH2000_BL_ON, 0);
		if (!ret)
			bl->level = 0;
		return ret;
	}

	if (!bl->level) {
		ret = i2c_smbus_write_byte_data(client, PCH2000_BL_ON, 1);
		if (ret)
			return ret;
	}
	while (target > bl->level + PCH2000_BL_RAMP) {
		ret = i2c_smbus_write_byte_data(client, PCH2000_BL_LEVEL,
						bl->level + PCH2000_BL_RAMP);
		if (ret)
			return ret;
		bl->level += PCH2000_BL_RAMP;
		usleep_range(16000, 17000);
	}
	ret = i2c_smbus_write_byte_data(client, PCH2000_BL_LEVEL, target);
	if (!ret)
		bl->level = target;
	return ret;
}

static int pch2000_bl_update_status(struct backlight_device *bd)
{
	struct pch2000_bl *bl = bl_get_data(bd);
	unsigned int step = backlight_get_brightness(bd);

	return pch2000_bl_set_level(bl, backlight_is_blank(bd) ? 0 : pch2000_bl_levels[step]);
}

static const struct backlight_ops pch2000_bl_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = pch2000_bl_update_status,
};

static int pch2000_bl_probe(struct i2c_client *client)
{
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = ARRAY_SIZE(pch2000_bl_levels) - 1,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct device *dev = &client->dev;
	struct backlight_device *bd;
	struct pch2000_bl *bl;
	u32 brightness = 0;
	int level;

	bl = devm_kzalloc(dev, sizeof(*bl), GFP_KERNEL);
	if (!bl)
		return -ENOMEM;
	bl->client = client;

	/* The boot firmware's level, to start from without a step. */
	level = i2c_smbus_read_byte_data(client, PCH2000_BL_LEVEL);
	if (level < 0)
		return dev_err_probe(dev, level, "the backlight does not answer\n");
	bl->level = level;

	device_property_read_u32(dev, "default-brightness", &brightness);
	props.brightness = min_t(u32, brightness, props.max_brightness);

	bd = devm_backlight_device_register(dev, dev_name(dev), dev, bl, &pch2000_bl_ops, &props);
	if (IS_ERR(bd))
		return dev_err_probe(dev, PTR_ERR(bd), "cannot register the backlight\n");

	return backlight_update_status(bd);
}

static const struct of_device_id pch2000_bl_of_match[] = {
	{ .compatible = "sony,pch-2000-backlight" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pch2000_bl_of_match);

static const struct i2c_device_id pch2000_bl_ids[] = {
	{ "pch-2000-backlight" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(i2c, pch2000_bl_ids);

static struct i2c_driver pch2000_bl_driver = {
	.driver = {
		.name = "sony-pch2000-bl",
		.of_match_table = pch2000_bl_of_match,
	},
	.id_table = pch2000_bl_ids,
	.probe = pch2000_bl_probe,
};
module_i2c_driver(pch2000_bl_driver);

MODULE_DESCRIPTION("PlayStation Vita PCH-2000 LCD backlight");
MODULE_LICENSE("GPL");

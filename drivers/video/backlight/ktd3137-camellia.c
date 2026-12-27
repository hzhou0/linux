// SPDX-License-Identifier: GPL-2.0-only
/* Kinetic KTD3137 backlight using the firmware configuration on Xiaomi Camellia. */

#include <linux/backlight.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/regmap.h>

#define KTD3137_DEVICE_ID		0x00
#define KTD3137_MODE			0x02
#define KTD3137_MODE_BACKLIGHT		BIT(0)
#define KTD3137_BRIGHTNESS_LSB		0x04
#define KTD3137_BRIGHTNESS_MSB		0x05
#define KTD3137_STATUS			0x0a
#define KTD3137_BRIGHTNESS_LOW_MASK	GENMASK(2, 0)
#define KTD3137_MAX_BRIGHTNESS		2047

static int ktd3137_camellia_read_brightness(struct regmap *map)
{
	unsigned int mode, msb, lsb;
	int ret;

	ret = regmap_read(map, KTD3137_MODE, &mode);
	if (ret)
		return ret;
	if (!(mode & KTD3137_MODE_BACKLIGHT))
		return 0;

	ret = regmap_read(map, KTD3137_BRIGHTNESS_LSB, &lsb);
	if (ret)
		return ret;
	ret = regmap_read(map, KTD3137_BRIGHTNESS_MSB, &msb);
	if (ret)
		return ret;

	return (msb << 3) | (lsb & KTD3137_BRIGHTNESS_LOW_MASK);
}

static int ktd3137_camellia_update(struct backlight_device *backlight)
{
	struct regmap *map = bl_get_data(backlight);
	int brightness = backlight_get_brightness(backlight);
	int ret;

	if (!brightness)
		return regmap_clear_bits(map, KTD3137_MODE, KTD3137_MODE_BACKLIGHT);

	/* The low bits only take effect when the high bits are written. */
	ret = regmap_write(map, KTD3137_BRIGHTNESS_LSB,
			   brightness & KTD3137_BRIGHTNESS_LOW_MASK);
	if (ret)
		return ret;
	ret = regmap_write(map, KTD3137_BRIGHTNESS_MSB, brightness >> 3);
	if (ret)
		return ret;

	return regmap_set_bits(map, KTD3137_MODE, KTD3137_MODE_BACKLIGHT);
}

static int ktd3137_camellia_get(struct backlight_device *backlight)
{
	return ktd3137_camellia_read_brightness(bl_get_data(backlight));
}

static const struct backlight_ops ktd3137_camellia_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = ktd3137_camellia_update,
	.get_brightness = ktd3137_camellia_get,
};

static const struct regmap_config ktd3137_camellia_regmap = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = KTD3137_STATUS,
};

static int ktd3137_camellia_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.max_brightness = KTD3137_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_LINEAR,
	};
	struct backlight_device *backlight;
	struct regmap *map;
	unsigned int id;
	int ret;

	map = devm_regmap_init_i2c(client, &ktd3137_camellia_regmap);
	if (IS_ERR(map))
		return PTR_ERR(map);

	ret = regmap_read(map, KTD3137_DEVICE_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "could not read KTD3137 device ID\n");
	if (id != 0x18)
		return dev_err_probe(dev, -ENODEV, "unsupported KTD3137 device ID %#x\n", id);

	/* Keep the current panel output configuration and brightness at probe. */
	ret = ktd3137_camellia_read_brightness(map);
	if (ret < 0)
		return dev_err_probe(dev, ret, "could not read boot backlight level\n");
	props.brightness = ret;

	backlight = devm_backlight_device_register(dev, "camellia-backlight", dev,
						  map, &ktd3137_camellia_ops, &props);
	return PTR_ERR_OR_ZERO(backlight);
}

static const struct of_device_id ktd3137_camellia_of_match[] = {
	{ .compatible = "xiaomi,camellia-ktd3137" },
	{ }
};
MODULE_DEVICE_TABLE(of, ktd3137_camellia_of_match);

static struct i2c_driver ktd3137_camellia_driver = {
	.driver = {
		.name = "ktd3137-camellia",
		.of_match_table = ktd3137_camellia_of_match,
	},
	.probe = ktd3137_camellia_probe,
};
module_i2c_driver(ktd3137_camellia_driver);

MODULE_DESCRIPTION("Kinetic KTD3137 LCD backlight on Xiaomi Camellia");
MODULE_LICENSE("GPL");

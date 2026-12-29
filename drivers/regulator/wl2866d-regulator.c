// SPDX-License-Identifier: GPL-2.0-only
/*
 * Willsemi WL2866D, four LDOs for camera modules
 */

#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define WL2866D_CHIP_ID		0x00
#define WL2866D_DVDD1		0x03
#define WL2866D_DVDD2		0x04
#define WL2866D_AVDD1		0x05
#define WL2866D_AVDD2		0x06
#define WL2866D_ENABLE		0x0e

static const struct regulator_ops wl2866d_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
	.list_voltage = regulator_list_voltage_linear,
	.map_voltage = regulator_map_voltage_linear,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
};

#define WL2866D_LDO(_id, _name, _reg, _min, _step, _max) {		\
	.id = _id,							\
	.name = _name,							\
	.of_match = _name,						\
	.regulators_node = "regulators",				\
	.ops = &wl2866d_ops,						\
	.type = REGULATOR_VOLTAGE,					\
	.owner = THIS_MODULE,						\
	.min_uV = _min,							\
	.uV_step = _step,						\
	.n_voltages = ((_max) - (_min)) / (_step) + 1,			\
	.vsel_reg = _reg,						\
	.vsel_mask = 0xff,						\
	.enable_reg = WL2866D_ENABLE,					\
	.enable_mask = BIT(_id),					\
}

static const struct regulator_desc wl2866d_regulators[] = {
	WL2866D_LDO(0, "dvdd1", WL2866D_DVDD1, 600000, 6000, 1800000),
	WL2866D_LDO(1, "dvdd2", WL2866D_DVDD2, 600000, 6000, 1800000),
	WL2866D_LDO(2, "avdd1", WL2866D_AVDD1, 1200000, 12500, 4300000),
	WL2866D_LDO(3, "avdd2", WL2866D_AVDD2, 1200000, 12500, 4300000),
};

static const struct regmap_config wl2866d_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = WL2866D_ENABLE,
};

static int wl2866d_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct regulator_config config = { .dev = dev };
	struct regulator_dev *rdev;
	struct regmap *regmap;
	unsigned int id;
	int ret;

	regmap = devm_regmap_init_i2c(client, &wl2866d_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap), "failed to init regmap\n");

	ret = regmap_read(regmap, WL2866D_CHIP_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the chip id\n");
	dev_dbg(dev, "chip id 0x%02x\n", id);

	for (unsigned int i = 0; i < ARRAY_SIZE(wl2866d_regulators); i++) {
		rdev = devm_regulator_register(dev, &wl2866d_regulators[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev), "failed to register %s\n",
					     wl2866d_regulators[i].name);
	}

	return 0;
}

static const struct of_device_id wl2866d_of_match[] = {
	{ .compatible = "willsemi,wl2866d" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, wl2866d_of_match);

static struct i2c_driver wl2866d_driver = {
	.driver = {
		.name = "wl2866d",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = wl2866d_of_match,
	},
	.probe = wl2866d_probe,
};
module_i2c_driver(wl2866d_driver);

MODULE_DESCRIPTION("Willsemi WL2866D regulator driver");
MODULE_LICENSE("GPL");

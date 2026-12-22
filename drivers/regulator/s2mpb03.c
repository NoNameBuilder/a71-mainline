// SPDX-License-Identifier: GPL-2.0+
/*
 * Samsung S2MPB03 companion PMIC regulator driver (7 LDOs).
 * Standalone I2C driver; registers only LDOs named in DT.
 */

#include <linux/array_size.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>

enum s2mpb03_reg {
	S2MPB03_REG_PMIC_ID,
	S2MPB03_REG_STATUS,
	S2MPB03_REG_CTRL,
	S2MPB03_REG_LDO1_CTRL,
	S2MPB03_REG_LDO2_CTRL,
	S2MPB03_REG_LDO3_CTRL,
	S2MPB03_REG_LDO4_CTRL,
	S2MPB03_REG_LDO5_CTRL,
	S2MPB03_REG_LDO6_CTRL,
	S2MPB03_REG_LDO7_CTRL,
	S2MPB03_REG_LDO_SLEW1,
	S2MPB03_REG_LDO_SLEW2,
};

enum s2mpb03_id {
	S2MPB03_LDO1,
	S2MPB03_LDO2,
	S2MPB03_LDO3,
	S2MPB03_LDO4,
	S2MPB03_LDO5,
	S2MPB03_LDO6,
	S2MPB03_LDO7,
};

#define S2MPB03_LDO_MIN1	700000
#define S2MPB03_LDO_MIN2	1800000
#define S2MPB03_LDO_STEP1	25000
#define S2MPB03_LDO_STEP2	12500
#define S2MPB03_LDO_VSEL_MASK	0x3f
#define S2MPB03_LDO_ENABLE_MASK	0x80
#define S2MPB03_LDO_N_VOLTAGES	(S2MPB03_LDO_VSEL_MASK + 1)
#define S2MPB03_RAMP_DELAY	12000
#define S2MPB03_ENABLE_TIME_LDO	150

static const struct regulator_ops s2mpb03_ldo_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
};

#define S2MPB03_LDO_DESC(num, min, step) {		\
	.name		= "LDO"#num,			\
	.of_match	= of_match_ptr("LDO"#num),	\
	.regulators_node = of_match_ptr("regulators"),	\
	.id		= S2MPB03_LDO##num,		\
	.ops		= &s2mpb03_ldo_ops,		\
	.type		= REGULATOR_VOLTAGE,		\
	.owner		= THIS_MODULE,			\
	.min_uV		= min,				\
	.uV_step	= step,				\
	.n_voltages	= S2MPB03_LDO_N_VOLTAGES,	\
	.ramp_delay	= S2MPB03_RAMP_DELAY,		\
	.vsel_reg	= S2MPB03_REG_LDO1_CTRL + num - 1,\
	.vsel_mask	= S2MPB03_LDO_VSEL_MASK,		\
	.enable_reg	= S2MPB03_REG_LDO1_CTRL + num - 1,\
	.enable_mask	= S2MPB03_LDO_ENABLE_MASK,	\
	.enable_time	= S2MPB03_ENABLE_TIME_LDO	\
}

/* min/step per vendor descs: LDO1,2,4 = 700mV/12.5mV; LDO3 = 700mV/25mV;
 * LDO5,6,7 = 1800mV/25mV. */
static const struct regulator_desc s2mpb03_regulators[] = {
	S2MPB03_LDO_DESC(1, S2MPB03_LDO_MIN1, S2MPB03_LDO_STEP2),
	S2MPB03_LDO_DESC(2, S2MPB03_LDO_MIN1, S2MPB03_LDO_STEP2),
	S2MPB03_LDO_DESC(3, S2MPB03_LDO_MIN1, S2MPB03_LDO_STEP1),
	S2MPB03_LDO_DESC(4, S2MPB03_LDO_MIN1, S2MPB03_LDO_STEP2),
	S2MPB03_LDO_DESC(5, S2MPB03_LDO_MIN2, S2MPB03_LDO_STEP1),
	S2MPB03_LDO_DESC(6, S2MPB03_LDO_MIN2, S2MPB03_LDO_STEP1),
	S2MPB03_LDO_DESC(7, S2MPB03_LDO_MIN2, S2MPB03_LDO_STEP1),
};

static const struct regmap_config s2mpb03_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= S2MPB03_REG_LDO_SLEW2,
};

static int s2mpb03_additional_reg_init(struct device *dev,
				       struct regmap *regmap)
{
	/* Vendor additional_reg_init (s2mpb03.c:439-445). */
	static const struct {
		unsigned int reg, mask, val;
	} init[] = {
		/* disable LDO2 remote sense */
		{ S2MPB03_REG_LDO_SLEW1, 0x01, 0x00 },
		/* LDO5[7:6], LDO6[5:4] soft start 10mV/us */
		{ S2MPB03_REG_LDO_SLEW2, 0xf0, 0x00 },
		/* enable LDO2 DRAM discharge */
		{ S2MPB03_REG_LDO_SLEW2, 0x02, 0x02 },
	};
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(init); i++) {
		ret = regmap_update_bits(regmap, init[i].reg, init[i].mask,
					 init[i].val);
		if (ret) {
			dev_err(dev, "reg %u init failed: %d\n",
				init[i].reg, ret);
			return ret;
		}
	}

	return 0;
}

static int s2mpb03_probe(struct i2c_client *i2c)
{
	struct regulator_config config = { };
	struct of_regulator_match *rdata;
	struct device_node *regulators_np;
	struct regmap *regmap;
	unsigned int i;
	int ret;

	regmap = devm_regmap_init_i2c(i2c, &s2mpb03_regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	if (of_property_read_bool(i2c->dev.of_node, "additional_reg_init")) {
		ret = s2mpb03_additional_reg_init(&i2c->dev, regmap);
		if (ret)
			return ret;
	}

	rdata = devm_kcalloc(&i2c->dev, ARRAY_SIZE(s2mpb03_regulators),
			     sizeof(*rdata), GFP_KERNEL);
	if (!rdata)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(s2mpb03_regulators); i++)
		rdata[i].name = s2mpb03_regulators[i].name;

	regulators_np = of_get_child_by_name(i2c->dev.of_node, "regulators");
	if (!regulators_np) {
		dev_err(&i2c->dev, "could not find regulators sub-node\n");
		return -ENODEV;
	}
	ret = of_regulator_match(&i2c->dev, regulators_np, rdata,
				 ARRAY_SIZE(s2mpb03_regulators));
	of_node_put(regulators_np);
	if (ret < 0)
		return ret;

	config.dev = &i2c->dev;
	config.regmap = regmap;
	for (i = 0; i < ARRAY_SIZE(s2mpb03_regulators); i++) {
		struct regulator_dev *rdev;

		if (!rdata[i].init_data)
			continue;	/* register only DT-named LDOs */

		config.init_data = rdata[i].init_data;
		config.of_node = rdata[i].of_node;
		rdev = devm_regulator_register(&i2c->dev,
					       &s2mpb03_regulators[i],
					       &config);
		if (IS_ERR(rdev)) {
			dev_err(&i2c->dev, "regulator init failed for %d\n",
				i);
			return PTR_ERR(rdev);
		}
	}

	return 0;
}

static const struct of_device_id s2mpb03_of_match[] = {
	{ .compatible = "samsung,s2mpb03pmic" },
	{ .compatible = "samsung,s2mpb03" },
	{ }
};
MODULE_DEVICE_TABLE(of, s2mpb03_of_match);

static const struct i2c_device_id s2mpb03_i2c_id[] = {
	{ "s2mpb03", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s2mpb03_i2c_id);

static struct i2c_driver s2mpb03_driver = {
	.driver = {
		.name		= "s2mpb03-regulator",
		.of_match_table	= s2mpb03_of_match,
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe		= s2mpb03_probe,
	.id_table	= s2mpb03_i2c_id,
};
module_i2c_driver(s2mpb03_driver);

MODULE_DESCRIPTION("Samsung S2MPB03 Regulator Driver");
MODULE_LICENSE("GPL");

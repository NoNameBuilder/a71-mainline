// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM6150 vibrator LDO regulator (SPMI SID1 @0x5300).
 *
 * Standalone mainline regulator_dev for the vibrator LDO block that
 * downstream leds-qpnp-vibrator-ldo.c drove ad-hoc. The register map
 * follows the downstream driver: STATUS1 0x08 VREG_READY BIT(7),
 * polled at 100 us for up to 1000 us; VSET_LB 0x40 + VSET_HB 0x41
 * (2-byte little-endian raw mV); EN_CTL 0x46 ENABLE BIT(7).
 * Voltage range 1504000..3544000 uV with 8000 uV steps.
 *
 * Downstream qpnp_vib_ldo_set_voltage() rounds the requested voltage
 * up to the 8000 uV grid, so the A71 DTS fixes min=max=3304000 uV
 * (selector 225, VSET 0xE8/0x0C), the grid-aligned encoding of stock's
 * nominal 3.3 V rail.
 */

#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/machine.h>
#include <linux/regulator/of_regulator.h>
#include <linux/slab.h>

#include <asm/byteorder.h>

#define VIB_STATUS1		0x08
#define VIB_VREG_READY		BIT(7)
#define VIB_VSET_LB		0x40
#define VIB_EN_CTL		0x46
#define VIB_EN			BIT(7)

#define VIB_MIN_UV		1504000
#define VIB_MAX_UV		3544000
#define VIB_STEP_UV		8000

struct pm6150_vib_reg {
	struct device *dev;
	struct regmap *regmap;
	unsigned int base;
};

static int vib_reg_poll_ready(struct pm6150_vib_reg *vib)
{
	unsigned int val;
	int ret;

	/* Downstream poll: 100 us sleep, 1000 us timeout (c:70-89). */
	ret = regmap_read_poll_timeout(vib->regmap, vib->base + VIB_STATUS1,
				       val, val & VIB_VREG_READY, 100, 1000);
	if (ret < 0)
		dev_err(vib->dev, "vreg_ready poll timeout %d\n", ret);
	return ret;
}

static int vib_reg_write_voltage(struct pm6150_vib_reg *vib, unsigned int uV)
{
	__le16 val = cpu_to_le16(DIV_ROUND_UP(uV, 1000));

	return regmap_bulk_write(vib->regmap, vib->base + VIB_VSET_LB,
				 &val, sizeof(val));
}

static int vib_reg_enable(struct regulator_dev *rdev)
{
	struct pm6150_vib_reg *vib = rdev_get_drvdata(rdev);
	int ret;

	ret = regmap_update_bits(vib->regmap, vib->base + VIB_EN_CTL,
				 VIB_EN, VIB_EN);
	if (ret)
		return ret;

	ret = vib_reg_poll_ready(vib);
	if (ret) {
		/* Downstream keeps the LDO disabled on poll timeout. */
		regmap_update_bits(vib->regmap, vib->base + VIB_EN_CTL,
				   VIB_EN, 0);
		return ret;
	}
	return 0;
}

static int vib_reg_set_voltage_sel(struct regulator_dev *rdev,
				   unsigned int selector)
{
	struct pm6150_vib_reg *vib = rdev_get_drvdata(rdev);
	unsigned int val;
	int ret, uV;

	uV = regulator_list_voltage_linear_range(rdev, selector);
	if (uV < 0)
		return uV;

	ret = vib_reg_write_voltage(vib, uV);
	if (ret)
		return ret;

	/* Downstream re-polls VREG_READY only when already enabled. */
	ret = regmap_read(vib->regmap, vib->base + VIB_EN_CTL, &val);
	if (ret)
		return ret;
	if (val & VIB_EN)
		return vib_reg_poll_ready(vib);
	return 0;
}

static int vib_reg_get_voltage_sel(struct regulator_dev *rdev)
{
	struct pm6150_vib_reg *vib = rdev_get_drvdata(rdev);
	__le16 val;
	unsigned int uV;
	int ret;

	ret = regmap_bulk_read(vib->regmap, vib->base + VIB_VSET_LB,
			       &val, sizeof(val));
	if (ret)
		return ret;

	uV = le16_to_cpu(val) * 1000;
	return regulator_map_voltage_linear_range(rdev, uV, INT_MAX);
}

static const struct linear_range vib_reg_ranges[] = {
	REGULATOR_LINEAR_RANGE(VIB_MIN_UV, 0, VIB_MAX_UV, VIB_STEP_UV),
};

static const struct regulator_ops vib_reg_ops = {
	.enable			= vib_reg_enable,
	.disable		= regulator_disable_regmap,
	.is_enabled		= regulator_is_enabled_regmap,
	.set_voltage_sel	= vib_reg_set_voltage_sel,
	.get_voltage_sel	= vib_reg_get_voltage_sel,
	.list_voltage		= regulator_list_voltage_linear,
};

static int vib_reg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pm6150_vib_reg *vib;
	struct regulator_desc *desc;
	struct regulator_config cfg = { };
	struct regulator_init_data *init_data;
	struct regulator_dev *rdev;
	unsigned int base, sel, min_uV, max_uV;
	int ret;

	ret = of_property_read_u32(dev->of_node, "reg", &base);
	if (ret < 0) {
		dev_err(dev, "no base address found\n");
		return ret;
	}

	vib = devm_kzalloc(dev, sizeof(*vib), GFP_KERNEL);
	if (!vib)
		return -ENOMEM;
	vib->dev = dev;
	vib->base = base;

	vib->regmap = dev_get_regmap(dev->parent, NULL);
	if (!vib->regmap)
		return -ENODEV;

	desc = devm_kzalloc(dev, sizeof(*desc), GFP_KERNEL);
	if (!desc)
		return -ENOMEM;
	desc->name = "vibrator";
	desc->ops = &vib_reg_ops;
	desc->type = REGULATOR_VOLTAGE;
	desc->owner = THIS_MODULE;
	desc->min_uV = VIB_MIN_UV;
	desc->uV_step = VIB_STEP_UV;
	desc->n_voltages = (VIB_MAX_UV - VIB_MIN_UV) / VIB_STEP_UV + 1;
	desc->linear_ranges = vib_reg_ranges;
	desc->n_linear_ranges = ARRAY_SIZE(vib_reg_ranges);
	desc->enable_reg = base + VIB_EN_CTL;
	desc->enable_mask = VIB_EN;
	desc->enable_val = VIB_EN;

	init_data = of_get_regulator_init_data(dev, dev->of_node, desc);
	if (!init_data)
		return -ENOMEM;

	cfg.dev = dev;
	cfg.init_data = init_data;
	cfg.of_node = dev->of_node;
	cfg.regmap = vib->regmap;
	cfg.driver_data = vib;

	rdev = devm_regulator_register(dev, desc, &cfg);
	if (IS_ERR(rdev)) {
		ret = PTR_ERR(rdev);
		dev_err(dev, "failed to register vibrator regulator %d\n", ret);
		return ret;
	}

	/*
	 * Fixed-rail DTS (min == max): program VSET now while the rail is
	 * still off, so enable-only consumers do not inherit whatever the
	 * bootloader left in 0x40/0x41. Variable-constraint boots skip this.
	 */
	min_uV = init_data->constraints.min_uV;
	max_uV = init_data->constraints.max_uV;
	if (min_uV && min_uV == max_uV) {
		sel = DIV_ROUND_UP(min_uV - VIB_MIN_UV, VIB_STEP_UV);
		if (sel >= desc->n_voltages)
			return -EINVAL;
		ret = vib_reg_write_voltage(vib,
					    VIB_MIN_UV + sel * VIB_STEP_UV);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct of_device_id vib_reg_match[] = {
	{ .compatible = "qcom,pm6150-vib-reg" },
	{ }
};
MODULE_DEVICE_TABLE(of, vib_reg_match);

static struct platform_driver vib_reg_driver = {
	.probe		= vib_reg_probe,
	.driver		= {
		.name		= "qcom-pm6150-vib-regulator",
		.probe_type	= PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table	= vib_reg_match,
	},
};
module_platform_driver(vib_reg_driver);

MODULE_ALIAS("platform:qcom-pm6150-vib-regulator");
MODULE_DESCRIPTION("Qualcomm PM6150 vibrator LDO regulator");
MODULE_LICENSE("GPL");

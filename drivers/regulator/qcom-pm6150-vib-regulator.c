// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm PM6150 vibrator LDO regulator (SPMI SID1 @0x5300).
 *
 * DRAFT (VIBLDO lane, lane-local, unreviewed, not in tree): standalone
 * mainline regulator_dev for the block downstream
 * leds-qpnp-vibrator-ldo.c drove ad-hoc (dummy LED + hrtimers +
 * overdrive + sysfs; only the regulator piece is ported here).
 * Consumers: regulator-led (vled-supply) for an LDO-only falsifier
 * boot, and -- as a SEPARATE dependency, not part of this patch --
 * the VIBPORT GP1 FF skeleton (vcc-supply, tmp/lane_vibport/drafts/
 * drivers/input/misc/samsung-gp1-vibrator.c) or pwm-vibrator.
 * This patch applies and builds without that driver.
 *
 * Templates (in-tree, cited):
 *   probe skeleton: drivers/regulator/qcom_usb_vbus-regulator.c
 *     (single SPMI-PMIC child block, compatible qcom,pm8150b-vbus-reg;
 *     reg base read, dev_get_regmap(dev->parent), 
 *     of_get_regulator_init_data, PROBE_PREFER_ASYNCHRONOUS)
 *     and drivers/regulator/qcom_spmi-regulator.c:2527 (same parent
 *     regmap + platform_driver shape for SPMI children).
 *   voltage ops: drivers/regulator/qcom-pm8008-regulator.c
 *     (LDO_VSET_LB 0x40 raw-mV little-endian bulk write,
 *     LDO_ENABLE_REG 0x46 BIT(7), pldo range 1504000 uV / 8000 step,
 *     set/get_voltage_sel, regulator_*_regmap enable helpers).
 *   register map: downstream leds-qpnp-vibrator-ldo.c:27-38,70-154
 *     STATUS1 0x08 VREG_READY BIT(7), poll 100us/1000us;
 *     VSET_LB 0x40 + VSET_HB 0x41 (2-byte bulk, raw mV);
 *     EN_CTL 0x46 ENABLE BIT(7). Range 1504000..3544000 uV, 8000 step.
 *     (mainline pm8xxx-vibrator.c:54-65 pmi632_regs agrees.)
 *
 * Why a new driver (reuse checked in vibport_report.md section 2):
 * regulator-fixed has no regmap VSET/poll, leds-gpio is GPIO-only,
 * RPMH rails do not include this SPMI block, qcom-spmi-regulator has
 * no pm6150 compatible and a different voltage encoding.
 *
 * Voltage note: downstream qpnp_vib_ldo_set_voltage() rounds the
 * 3300000 uV DT value UP to the 8000 uV grid (roundup/1000) before
 * writing, i.e. 3304000 uV raw (selector 225, VSET 0xE8/0x0C).
 * The A71 DTS therefore fixes min=max=3304000, which is the only
 * grid-aligned encoding of stock's nominal 3.3 V rail.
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
	 * Fixed-rail DTS (min == max): program VSET now, rail still off.
	 * Enable-only consumers (the separate GP1 skeleton calls only
	 * regulator_enable) must not inherit whatever the bootloader
	 * left in 0x40/0x41. Variable-constraint boots skip this.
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
MODULE_DESCRIPTION("Qualcomm PM6150 vibrator LDO regulator (draft)");
MODULE_LICENSE("GPL");

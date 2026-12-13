// SPDX-License-Identifier: GPL-2.0
/*
 * drivers/mfd/s2mu106-irq.c - Interrupt controller for s2mu106
 *
 * Trimmed mainline import of downstream s2mu106_irq.c (526 lines):
 * charger group only (CHG_INT1..3, mask regs 0x08/0x09/0x0A,
 * source bit S2MU106_IRQSRC_CHG). MUIC/AFC/PM/MST/HAPTIC/HBST
 * groups dropped with their deferred cells (their register
 * headers are absent downstream-side anyway).
 *
 * Deliberate Tier-B deviation: top-level IPINT_MASK written 0xFF
 * (all groups masked). Downstream unmasks CHG here, but no child
 * consumes CHG IRQs in Tier-B (charger polls; downstream IVR
 * workqueue explicitly not ported), and unmasking before drain
 * semantics are hw-verified risks an IRQ storm on the level-low
 * TLMM68 line. The chip, threaded handler (IPINT drain +
 * CHG_INT1..3 bulk read) and per-source mask plumbing are all
 * registered; unmasking is a one-line change plus a consumer.
 * Legacy irq_alloc_descs() domain kept for import parity;
 * irq-domain conversion is separate cleanup.
 *
 * Copyright (C) 2018 Samsung Electronics
 */
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/mfd/samsung/s2mu106.h>

static const u8 s2mu106_mask_reg[] = {
	[CHG_INT1] = S2MU106_CHG_INT1M,
	[CHG_INT2] = S2MU106_CHG_INT2M,
	[CHG_INT3] = S2MU106_CHG_INT3M,
};

struct s2mu106_irq_data {
	int mask;
	enum s2mu106_irq_source group;
};

static struct i2c_client *get_i2c(struct s2mu106_dev *s2mu106,
				  enum s2mu106_irq_source src)
{
	switch (src) {
	case CHG_INT1 ... CHG_INT3:
		return s2mu106->i2c;
	default:
		return ERR_PTR(-EINVAL);
	}
}

#define DECLARE_IRQ(idx, _group, _mask)		\
	[(idx)] = { .group = (_group), .mask = (_mask) }
/* Mask bits verbatim from downstream s2mu106_irq.c:123-147. */
static const struct s2mu106_irq_data s2mu106_irqs[] = {
	DECLARE_IRQ(S2MU106_CHG1_IRQ_SYS,	CHG_INT1,	1 << 0),
	DECLARE_IRQ(S2MU106_CHG1_IRQ_CV,	CHG_INT1,	1 << 1),
	DECLARE_IRQ(S2MU106_CHG1_IRQ_CHG_Fault,	CHG_INT1,	1 << 2),
	DECLARE_IRQ(S2MU106_CHG1_IRQ_CHG_RSTART, CHG_INT1,	1 << 3),
	DECLARE_IRQ(S2MU106_CHG1_IRQ_DONE,	CHG_INT1,	1 << 4),
	DECLARE_IRQ(S2MU106_CHG1_IRQ_TOP_OFF,	CHG_INT1,	1 << 5),
	DECLARE_IRQ(S2MU106_CHG1_IRQ_WCIN,	CHG_INT1,	1 << 6),
	DECLARE_IRQ(S2MU106_CHG1_IRQ_CHGIN,	CHG_INT1,	1 << 7),

	DECLARE_IRQ(S2MU106_CHG2_IRQ_ICR,	CHG_INT2,	1 << 0),
	DECLARE_IRQ(S2MU106_CHG2_IRQ_IVR,	CHG_INT2,	1 << 1),
	DECLARE_IRQ(S2MU106_CHG2_IRQ_AICL,	CHG_INT2,	1 << 2),
	DECLARE_IRQ(S2MU106_CHG2_IRQ_DET_BAT,	CHG_INT2,	1 << 3),
	DECLARE_IRQ(S2MU106_CHG2_IRQ_BAT,	CHG_INT2,	1 << 4),
	DECLARE_IRQ(S2MU106_CHG2_IRQ_BATN_OPEN,	CHG_INT2,	1 << 5),
	DECLARE_IRQ(S2MU106_CHG2_IRQ_BATP_OPEN,	CHG_INT2,	1 << 6),
	DECLARE_IRQ(S2MU106_CHG2_IRQ_QBAT_OFF,	CHG_INT2,	1 << 7),

	DECLARE_IRQ(S2MU106_CHG3_IRQ_BST,	CHG_INT3,	1 << 0),
	DECLARE_IRQ(S2MU106_CHG3_IRQ_TX,	CHG_INT3,	1 << 1),
	DECLARE_IRQ(S2MU106_CHG3_IRQ_OTG,	CHG_INT3,	1 << 2),
	DECLARE_IRQ(S2MU106_CHG3_IRQ_VBUS_Short, CHG_INT3,	1 << 3),
	DECLARE_IRQ(S2MU106_CHG3_IRQ_MaxDuty,	CHG_INT3,	1 << 4),
	DECLARE_IRQ(S2MU106_CHG3_IRQ_PEdone,	CHG_INT3,	1 << 5),
	DECLARE_IRQ(S2MU106_CHG3_IRQ_BAT_Contact_CK_Done, CHG_INT3, 1 << 6),
};

static void s2mu106_irq_lock(struct irq_data *data)
{
	struct s2mu106_dev *s2mu106 = irq_get_chip_data(data->irq);

	mutex_lock(&s2mu106->irqlock);
}

static void s2mu106_irq_sync_unlock(struct irq_data *data)
{
	struct s2mu106_dev *s2mu106 = irq_get_chip_data(data->irq);
	int i;
	u8 mask_reg;
	struct i2c_client *i2c;

	if (s2mu106->change_irq_mask == false)
		goto skip;

	for (i = 0; i < S2MU106_IRQ_GROUP_NR; i++) {
		mask_reg = s2mu106_mask_reg[i];
		i2c = get_i2c(s2mu106, i);

		if (mask_reg == S2MU106_REG_INVALID ||
				IS_ERR_OR_NULL(i2c))
			continue;
		s2mu106->irq_masks_cache[i] = s2mu106->irq_masks_cur[i];

		s2mu106_write_reg(i2c, s2mu106_mask_reg[i],
				s2mu106->irq_masks_cur[i]);
	}

	s2mu106->change_irq_mask = false;
skip:
	mutex_unlock(&s2mu106->irqlock);
}

static const struct s2mu106_irq_data *
irq_to_s2mu106_irq(struct s2mu106_dev *s2mu106, int irq)
{
	return &s2mu106_irqs[irq - s2mu106->irq_base];
}

static void s2mu106_irq_mask(struct irq_data *data)
{
	struct s2mu106_dev *s2mu106 = irq_get_chip_data(data->irq);
	const struct s2mu106_irq_data *irq_data =
	    irq_to_s2mu106_irq(s2mu106, data->irq);

	if (irq_data->group >= S2MU106_IRQ_GROUP_NR)
		return;

	s2mu106->irq_masks_cur[irq_data->group] |= irq_data->mask;
	s2mu106->change_irq_mask = true;
}

static void s2mu106_irq_unmask(struct irq_data *data)
{
	struct s2mu106_dev *s2mu106 = irq_get_chip_data(data->irq);
	const struct s2mu106_irq_data *irq_data =
	    irq_to_s2mu106_irq(s2mu106, data->irq);

	if (irq_data->group >= S2MU106_IRQ_GROUP_NR)
		return;

	s2mu106->irq_masks_cur[irq_data->group] &= ~irq_data->mask;
	s2mu106->change_irq_mask = true;
}

static void s2mu106_irq_disable(struct irq_data *data)
{
	s2mu106_irq_mask(data);
}

static struct irq_chip s2mu106_irq_chip = {
	.name			= MFD_DEV_NAME,
	.irq_bus_lock		= s2mu106_irq_lock,
	.irq_bus_sync_unlock	= s2mu106_irq_sync_unlock,
	.irq_mask		= s2mu106_irq_mask,
	.irq_unmask		= s2mu106_irq_unmask,
	.irq_disable		= s2mu106_irq_disable,
};

static irqreturn_t s2mu106_irq_thread(int irq, void *data)
{
	struct s2mu106_dev *s2mu106 = data;
	u8 irq_reg[S2MU106_IRQ_GROUP_NR] = { 0, };
	int i, ret;
	u8 irq_src;

	ret = s2mu106_read_reg(s2mu106->i2c, S2MU106_REG_IPINT, &irq_src);
	if (ret) {
		dev_err(s2mu106->dev,
			"%s: Failed to read interrupt source: %d\n",
			__func__, ret);
		return IRQ_NONE;
	}
	dev_dbg(s2mu106->dev, "%s: Top interrupt(0x%02x)\n", __func__, irq_src);

	if (irq_src & S2MU106_IRQSRC_CHG) {
		ret = s2mu106_bulk_read(s2mu106->i2c, S2MU106_CHG_INT1,
			S2MU106_NUM_IRQ_CHG_REGS, &irq_reg[CHG_INT1]);
		if (ret) {
			dev_err(s2mu106->dev,
				"%s: Failed to read charger interrupt: %d\n",
				__func__, ret);
			return IRQ_NONE;
		}
		dev_dbg(s2mu106->dev, "%s() CHARGER interrupt(0x%02x, 0x%02x, 0x%02x)\n",
			__func__, irq_reg[CHG_INT1], irq_reg[CHG_INT2],
			irq_reg[CHG_INT3]);
	}

	/* Apply masking */
	for (i = 0; i < S2MU106_IRQ_GROUP_NR; i++)
		irq_reg[i] &= ~s2mu106->irq_masks_cur[i];

	/* Report */
	for (i = 0; i < S2MU106_IRQ_NR; i++) {
		if (irq_reg[s2mu106_irqs[i].group] & s2mu106_irqs[i].mask)
			handle_nested_irq(s2mu106->irq_base + i);
	}

	return IRQ_HANDLED;
}

int s2mu106_irq_init(struct s2mu106_dev *s2mu106)
{
	struct i2c_client *i2c = s2mu106->i2c;
	int i, ret;

	if (!s2mu106->irq) {
		dev_warn(s2mu106->dev, "No interrupt specified.\n");
		return 0;
	}

	mutex_init(&s2mu106->irqlock);

	s2mu106->irq_base = irq_alloc_descs(-1, 0, S2MU106_IRQ_NR, -1);
	if (s2mu106->irq_base < 0) {
		dev_err(s2mu106->dev, "%s: irq_alloc_descs Fail! ret(%d)\n",
			__func__, s2mu106->irq_base);
		return s2mu106->irq_base;
	}

	/* Mask individual interrupt sources */
	for (i = 0; i < S2MU106_IRQ_GROUP_NR; i++) {
		s2mu106->irq_masks_cur[i] = 0xff;
		s2mu106->irq_masks_cache[i] = 0xff;
		s2mu106_write_reg(i2c, s2mu106_mask_reg[i], 0xff);
	}

	/* Register with genirq */
	for (i = 0; i < S2MU106_IRQ_NR; i++) {
		int cur_irq = i + s2mu106->irq_base;

		irq_set_chip_data(cur_irq, s2mu106);
		irq_set_chip_and_handler(cur_irq, &s2mu106_irq_chip,
					 handle_level_irq);
		irq_set_nested_thread(cur_irq, 1);
		irq_set_noprobe(cur_irq);
	}

	/* Top level: keep every group masked (see header comment).
	 * Downstream unmasked CHG here (IPINT_MASK &= ~IRQSRC_CHG).
	 */
	s2mu106_write_reg(i2c, S2MU106_REG_IPINT_MASK, 0xff);
	dev_info(s2mu106->dev, "%s: init top-irq mask(0x%02x)\n",
		 __func__, 0xff);

	ret = request_threaded_irq(s2mu106->irq, NULL, s2mu106_irq_thread,
				   IRQF_TRIGGER_LOW | IRQF_ONESHOT,
				   "s2mu106-irq", s2mu106);
	if (ret) {
		dev_err(s2mu106->dev, "Failed to request IRQ %d: %d\n",
			s2mu106->irq, ret);
		irq_free_descs(s2mu106->irq_base, S2MU106_IRQ_NR);
		return ret;
	}

	return 0;
}

void s2mu106_irq_exit(struct s2mu106_dev *s2mu106)
{
	if (s2mu106->irq) {
		free_irq(s2mu106->irq, s2mu106);
		irq_free_descs(s2mu106->irq_base, S2MU106_IRQ_NR);
	}
}

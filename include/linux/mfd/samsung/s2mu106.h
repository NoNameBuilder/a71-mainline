/* SPDX-License-Identifier: GPL-2.0 */
/*
 * include/linux/mfd/samsung/s2mu106.h - S2MU106 MFD private header
 */
#ifndef __LINUX_MFD_S2MU106_PRIV_H
#define __LINUX_MFD_S2MU106_PRIV_H

#include <linux/i2c.h>
#include <linux/mutex.h>

struct gpio_desc;

#define MFD_DEV_NAME "s2mu106"

/* Shared slave (charger + RGB/FLED). DN: I2C_ADDR_PM (0x3D). */
#define I2C_ADDR_PM		(0x3D)

/* Master registers. DN s2mu106.h:51-54. */
#define S2MU106_REG_IPINT		0x00
#define S2MU106_REG_IPINT_MASK		0x07
#define S2MU106_REG_PMICID		0xF5
#define S2MU106_REG_PMICID_MASK		0x0F
#define S2MU106_REG_INVALID		0xFF

/* Charger IRQ regs + masks. DN s2mu106_charger.h:65-71. */
#define S2MU106_CHG_INT1	0x01
#define S2MU106_CHG_INT2	0x02
#define S2MU106_CHG_INT3	0x03
#define S2MU106_CHG_INT1M	0x08
#define S2MU106_CHG_INT2M	0x09
#define S2MU106_CHG_INT3M	0x0A

/* FLED IRQ regs + masks. */
#define S2MU106_FLED_INT1	0x04
#define S2MU106_FLED_INT2	0x05
#define S2MU106_FLED_INT1_MASK	0x0B
#define S2MU106_FLED_INT2_MASK	0x0C

#define S2MU106_NUM_IRQ_CHG_REGS	3
#define S2MU106_NUM_IRQ_LED_REGS	2
#define S2MU106_IRQSRC_FLED	(1 << 5)
#define S2MU106_IRQSRC_CHG	(1 << 6)

/* IRQ groups: charger and flash LED. */
enum s2mu106_irq_source {
	CHG_INT1,
	CHG_INT2,
	CHG_INT3,
	FLED_INT1,
	FLED_INT2,
	S2MU106_IRQ_GROUP_NR,
};

/* DN s2mu106.h:112-138. */
enum s2mu106_irq {
	S2MU106_CHG1_IRQ_SYS,
	S2MU106_CHG1_IRQ_CV,
	S2MU106_CHG1_IRQ_CHG_Fault,
	S2MU106_CHG1_IRQ_CHG_RSTART,
	S2MU106_CHG1_IRQ_DONE,
	S2MU106_CHG1_IRQ_TOP_OFF,
	S2MU106_CHG1_IRQ_WCIN,
	S2MU106_CHG1_IRQ_CHGIN,

	S2MU106_CHG2_IRQ_ICR,
	S2MU106_CHG2_IRQ_IVR,
	S2MU106_CHG2_IRQ_AICL,
	S2MU106_CHG2_IRQ_DET_BAT,
	S2MU106_CHG2_IRQ_BAT,
	S2MU106_CHG2_IRQ_BATN_OPEN,
	S2MU106_CHG2_IRQ_BATP_OPEN,
	S2MU106_CHG2_IRQ_QBAT_OFF,

	S2MU106_CHG3_IRQ_BST,
	S2MU106_CHG3_IRQ_TX,
	S2MU106_CHG3_IRQ_OTG,
	S2MU106_CHG3_IRQ_VBUS_Short,
	S2MU106_CHG3_IRQ_MaxDuty,
	S2MU106_CHG3_IRQ_PEdone,
	S2MU106_CHG3_IRQ_BAT_Contact_CK_Done,

	S2MU106_FLED1_IRQ_C2F_Vbyp_ovp_prot,
	S2MU106_FLED1_IRQ_C2F_Vbyp_OK_Warning,
	S2MU106_FLED1_IRQ_OPEN_CH3,
	S2MU106_FLED1_IRQ_OPEN_CH2,
	S2MU106_FLED1_IRQ_OPEN_CH1,
	S2MU106_FLED1_IRQ_SHORT_CH3,
	S2MU106_FLED1_IRQ_SHORT_CH2,
	S2MU106_FLED1_IRQ_SHORT_CH1,

	S2MU106_FLED2_IRQ_CH3_ON,
	S2MU106_FLED2_IRQ_CH2_ON,
	S2MU106_FLED2_IRQ_CH1_ON,
	S2MU106_FLED2_IRQ_TORCH_ON,
	S2MU106_FLED2_IRQ_LED_ON_TA_Detach,

	S2MU106_IRQ_NR,
};

struct s2mu106_dev {
	struct device *dev;
	struct i2c_client *i2c;		/* Slave addr = 0x3D */
	struct mutex i2c_lock;

	int irq;
	struct gpio_desc *irq_gpio;
	bool wakeup;
	int irq_base;
	bool change_irq_mask;
	struct mutex irqlock;
	int irq_masks_cur[S2MU106_IRQ_GROUP_NR];
	int irq_masks_cache[S2MU106_IRQ_GROUP_NR];

	u8 pmic_ver;	/* pmic version, S2MU106_REG_PMICID & mask */
};

extern int s2mu106_irq_init(struct s2mu106_dev *s2mu106);
extern void s2mu106_irq_exit(struct s2mu106_dev *s2mu106);

/* s2mu106 shared i2c API (mutex around each transaction). Callers
 * pass the parent @0x3D client; its clientdata is struct s2mu106_dev.
 */
extern int s2mu106_read_reg(struct i2c_client *i2c, u8 reg, u8 *dest);
extern int s2mu106_write_reg(struct i2c_client *i2c, u8 reg, u8 value);
extern int s2mu106_update_reg(struct i2c_client *i2c, u8 reg, u8 val, u8 mask);
extern int s2mu106_bulk_read(struct i2c_client *i2c, u8 reg, int count, u8 *buf);

struct power_supply;
extern int s2mu106_charger_update_reg(struct power_supply *psy, u8 reg,
				      u8 val, u8 mask);

#endif /* __LINUX_MFD_S2MU106_PRIV_H */

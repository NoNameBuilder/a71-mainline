// SPDX-License-Identifier: GPL-2.0-only
/*
 * EgisTec ET713 (ET7xxfamily) fingerprint sensor, SPI interface.
 *
 * Ported from the downstream Samsung ET7xx driver
 * (drivers/fingerprint/et7xx-spi.c + et7xx-spi_data_transfer.c),
 * SECURE (TZ) build ABI: probe + the vendor ioctl ABI on /dev/esfp0.
 * The stock A71 HAL expects the ENABLE_SENSORS_FPRINT_SECURE opcode set
 * (CPU speed-up, sensor type, clock disable, lockscreen/wakeup no-ops);
 * matching and image handling stay in the TZ applet / userspace HAL.
 *
 * A71 wiring: SE6 GENI-SPI at 20 MHz, reset on TLMM GPIO58, supply
 * pm6150l_l7, no DRDY line (polling only).
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define ET713_BUFSIZ		1024
#define ET713_MAX_BULK		(4 * 1024 * 1024)
#define ET713_SLOW_HZ		20000000

/* SPI opcodes (downstream et7xx.h) */
#define OP_REG_R		0x20
#define OP_REG_R_S		0x22
#define OP_REG_R_S_BW		0x23
#define OP_REG_W		0x24
#define OP_REG_W_S		0x26
#define OP_REG_W_S_BW		0x27
#define OP_EF_R			0x40
#define OP_EF_W			0x42
#define OP_FB_R			0x50
#define OP_FB_W			0x52
#define OP_ZAVG_R		0x60
#define OP_HSTG_R		0x62
#define OP_CIS_ADDR_R		0x71
#define OP_CIS_REG_W		0x70
#define OP_GET_FRAME		0x61
#define OP_PRE_CAPTURE		0x62

/* ioctl opcodes (non-SECURE set; _IOC_NR carries the EGIS message) */
#define FP_REGISTER_READ		0x01
#define FP_REGISTER_WRITE		0x02
#define FP_SENSOR_RESET			0x04
#define FP_POWER_CONTROL		0x05
#define FP_SET_SPI_CLOCK		0x06
#define FP_RESET_CONTROL		0x07
#define FP_CIS_REGISTER_READ		0x08
#define FP_CIS_REGISTER_WRITE		0x09
#define FP_CIS_PRE_CAPTURE		0x0A
#define FP_DISABLE_SPI_CLOCK		0x10
#define FP_CPU_SPEEDUP			0x11
#define FP_GET_IMG			0x12
#define FP_WRITE_IMG			0x13
#define FP_SET_SENSOR_TYPE		0x14
#define FP_GET_HSTG			0x15
#define FP_SET_LOCKSCREEN		0x16
#define FP_SET_WAKE_UP_SIGNAL		0x17
#define FP_SENSOR_ORIENT		0x19
#define FP_SPI_VALUE			0x1a
#define FP_IOCTL_RESERVED_01		0x1b
#define FP_IOCTL_RESERVED_02		0x1c
#define FP_MODEL_INFO			0x1f
#define FP_REGISTER_BREAD		0x20
#define FP_REGISTER_BWRITE		0x21
#define FP_REGISTER_BREAD_BACKWARD	0x24
#define FP_REGISTER_BWRITE_BACKWARD	0x25
#define FP_TRANSFER_COMMAND		0x0D
#define FP_GET_CIS_FRAME		0x03
#define FP_EEPROM_READ			0x80
#define FP_EEPROM_HIGH_SPEED_READ	0x81
#define FP_EEPROM_WRITE			0x82
#define FP_EEPROM_CHIP_ERASE		0x83
#define FP_EEPROM_SECTOR_ERASE		0x84
#define FP_EEPROM_BLOCK_ERASE		0x85
#define FP_EEPROM_WREN			0x86
#define FP_EEPROM_WRDI			0x87
#define FP_EEPROM_RSDR			0x88
#define FP_EEPROM_WRITE_IN_NON_TZ	0x8A
#define INT_TRIGGER_INIT		0xa4
#define INT_TRIGGER_CLOSE		0xa5
#define INT_TRIGGER_READ		0xa6
#define INT_TRIGGER_POLLING		0xa7
#define INT_TRIGGER_ABORT		0xa8

#define DIVISION_OF_IMAGE		4
#define LARGE_SPI_TRANSFER_BUFFER	64

struct egis_ioc_transfer {
	u8 *tx_buf;
	u8 *rx_buf;
	__u32 len;
	__u32 speed_hz;
	__u16 delay_usecs;
	__u8 bits_per_word;
	__u8 cs_change;
	__u8 opcode;
	__u8 pad[3];
};

#define EGIS_IOC_MAGIC	'k'
#define EGIS_MSGSIZE(N) \
	((((N) * (sizeof(struct egis_ioc_transfer))) < (1 << _IOC_SIZEBITS)) \
		? ((N) * (sizeof(struct egis_ioc_transfer))) : 0)
#define EGIS_IOC_MESSAGE(N) _IOW(EGIS_IOC_MAGIC, 0, char[EGIS_MSGSIZE(N)])

struct et713 {
	struct spi_device *spi;
	struct mutex lock;
	u8 *buf;			/* <= ET713_BUFSIZ burst scratch */
	struct gpio_desc *reset;
	struct gpio_desc *drdy;
	int drdy_irq;
	bool irq_on;
	struct regulator *vdd;
	bool powered;
	u32 orient;
	char model_info[16];
	int sensor_type;
	u32 spi_value;
	wait_queue_head_t wq;
	bool finger_on;
	int int_count;
	struct miscdevice misc;
	struct device *fp_dev;
};

static int et713_xfer(struct et713 *et, const void *tx, void *rx, size_t len)
{
	struct spi_transfer x = { .tx_buf = tx, .rx_buf = rx, .len = len };
	struct spi_message m;

	spi_message_init(&m);
	spi_message_add_tail(&x, &m);
	return spi_sync(et->spi, &m);
}

/* One-byte opcode + payload bulk transfers (efuse/frame/zavg/histogram). */
static int et713_bulk(struct et713 *et, u8 op, bool read,
		      void __user *ubuf, u32 len)
{
	size_t xlen = (size_t)len + 1;
	u8 *buf;
	int ret;

	if (len > ET713_MAX_BULK)
		return -EINVAL;
	if (xlen >= LARGE_SPI_TRANSFER_BUFFER && xlen % DIVISION_OF_IMAGE)
		xlen += DIVISION_OF_IMAGE - (xlen % DIVISION_OF_IMAGE);

	buf = kzalloc(xlen, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	buf[0] = op;
	if (!read && copy_from_user(buf + 1, ubuf, len)) {
		ret = -EFAULT;
		goto out;
	}
	ret = et713_xfer(et, buf, buf, xlen);
	if (!ret && read && copy_to_user(ubuf, buf + 1, len))
		ret = -EFAULT;
out:
	kfree(buf);
	return ret;
}

/* Poll a CIS helper transfer until the sensor ACKs with 0xAA. */
static int et713_wait_aa(struct et713 *et, u8 *tr, int tries)
{
	int i;

	for (i = 0; i < tries; i++) {
		int ret;

		tr[0] = 0x00;
		ret = et713_xfer(et, NULL, tr, 1);
		if (ret)
			return ret;
		if (tr[0] == 0xaa)
			return 0;
		usleep_range(10, 20);
	}
	return -ETIME;
}

static int et713_io_read_register(struct et713 *et, u8 *addr, u8 *buf)
{
	u8 addrval, val;
	int ret;

	if (copy_from_user(&addrval, (const u8 __user *)(uintptr_t)addr, 1))
		return -EFAULT;
	memset(et->buf, 0, 3);
	et->buf[0] = OP_REG_R;
	et->buf[1] = addrval;
	ret = et713_xfer(et, et->buf, et->buf, 3);
	if (ret)
		return ret;
	val = et->buf[2];
	if (copy_to_user((u8 __user *)(uintptr_t)buf, &val, 1))
		return -EFAULT;
	return 0;
}

static int et713_io_burst(struct et713 *et, bool read, bool backward,
			  struct egis_ioc_transfer *ioc)
{
	size_t len;
	int ret;

	if (!ioc->len || ioc->len + 2 > ET713_BUFSIZ)
		return -ENOMEM;
	len = read ? (size_t)ioc->len + 2 : (size_t)ioc->len + 1;
	memset(et->buf, 0, len);
	if (read)
		et->buf[0] = backward ? OP_REG_R_S_BW : OP_REG_R_S;
	else
		et->buf[0] = backward ? OP_REG_W_S_BW : OP_REG_W_S;
	if (copy_from_user(et->buf + 1,
			   (const u8 __user *)(uintptr_t)ioc->tx_buf,
			   read ? 1 : ioc->len))
		return -EFAULT;
	ret = et713_xfer(et, et->buf, et->buf, len);
	if (ret)
		return ret == -EIO ? ret : -ENOMEM;
	if (read && copy_to_user((u8 __user *)(uintptr_t)ioc->rx_buf,
				 et->buf + 2, ioc->len))
		return -EFAULT;
	return 0;
}

static int et713_io_write_register(struct et713 *et, u8 *buf)
{
	u8 val[2];

	if (copy_from_user(val, (const u8 __user *)(uintptr_t)buf, 2))
		return -EFAULT;
	memset(et->buf, 0, 3);
	et->buf[0] = OP_REG_W;
	et->buf[1] = val[0];
	et->buf[2] = val[1];
	return et713_xfer(et, et->buf, NULL, 3);
}

static int et713_io_read_cis_register(struct et713 *et, u8 *addr, u8 *buf)
{
	u8 tr[] = { OP_CIS_ADDR_R, 0x24, 0x00, 0x00, 0x00, 0x00 };
	u8 val;
	int ret;

	if (copy_from_user(&tr[2], (const u8 __user *)(uintptr_t)addr, 2))
		return -EFAULT;
	tr[5] = tr[0] + tr[1] + tr[2] + tr[3] + tr[4];
	ret = et713_xfer(et, tr, NULL, 6);
	if (ret)
		return ret;
	ret = et713_wait_aa(et, tr, 1000);
	if (ret && ret != -ETIME)
		return ret;

	tr[0] = 0x81;
	tr[1] = 0x24;
	tr[2] = tr[3] = tr[4] = 0x00;
	tr[5] = tr[0] + tr[1] + tr[2] + tr[3] + tr[4];
	ret = et713_xfer(et, tr, NULL, 6);
	if (ret)
		return ret;
	tr[0] = 0x00;
	ret = et713_xfer(et, NULL, tr, 1);
	if (ret)
		return ret;
	val = tr[0];
	if (copy_to_user((u8 __user *)(uintptr_t)buf, &val, 1))
		return -EFAULT;
	return 0;
}

static int et713_io_write_cis_register(struct et713 *et, u8 *buf)
{
	u8 tx[] = { OP_CIS_REG_W, 0x24, 0x00, 0x00, 0x00, 0x00 };
	u8 val[3];
	int ret;

	if (copy_from_user(val, (const u8 __user *)(uintptr_t)buf, 3))
		return -EFAULT;
	tx[2] = val[0];
	tx[3] = val[1];
	tx[4] = val[2];
	tx[5] = tx[0] + tx[1] + tx[2] + tx[3] + tx[4];
	ret = et713_xfer(et, tx, NULL, 6);
	if (ret)
		return ret;
	ret = et713_wait_aa(et, tx, 2000);
	/* Downstream only logs a CIS-write ACK timeout. */
	return ret == -ETIME ? 0 : ret;
}

static int et713_io_pre_capture(struct et713 *et)
{
	u8 tx[] = { OP_PRE_CAPTURE, 0x00, 0x00, 0x00, 0x00, 0x00 };
	int ret;

	tx[5] = tx[0] + tx[1] + tx[2] + tx[3] + tx[4];
	ret = et713_xfer(et, tx, NULL, 6);
	if (ret)
		return ret;
	return et713_wait_aa(et, tx, 8000);
}

static int et713_io_get_cis_frame(struct et713 *et, u8 *fr, u32 size)
{
	const u32 total = ((324 * 324) / 1024) * 1024 + 1024;
	u8 tx[] = { OP_GET_FRAME, 0x00, 0x00, 0x00, 0x00, 0x00 };
	u8 *buf;
	int ret;

	if (size > total)
		return -EINVAL;
	buf = kzalloc(total, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;

	tx[4] = 60;
	tx[5] = tx[0] + tx[1] + tx[2] + tx[3] + tx[4];
	ret = et713_xfer(et, tx, NULL, 6);
	if (!ret)
		ret = et713_xfer(et, NULL, buf, 60 * 1024);

	tx[2] = 60;
	tx[4] = 43;
	tx[5] = tx[0] + tx[1] + tx[2] + tx[3] + tx[4];
	if (!ret) {
		usleep_range(10 * 1000, 12 * 1000);
		ret = et713_xfer(et, tx, NULL, 6);
	}
	if (!ret)
		ret = et713_xfer(et, NULL, buf + 60 * 1024, total - 60 * 1024);
	if (!ret && copy_to_user((u8 __user *)(uintptr_t)fr, buf, size))
		ret = -EFAULT;
	kfree(buf);
	return ret;
}

static int et713_io_transfer_command(struct et713 *et, u8 *tx, u8 *rx, u32 size)
{
	u8 *tr;
	int ret;

	if (!size || size > ET713_MAX_BULK)
		return -EINVAL;
	tr = kzalloc(size, GFP_KERNEL);
	if (!tr)
		return -ENOMEM;
	if (copy_from_user(tr, (const u8 __user *)(uintptr_t)tx, size)) {
		ret = -EFAULT;
		goto out;
	}
	ret = et713_xfer(et, tr, tr, size);
	if (!ret && copy_to_user((u8 __user *)(uintptr_t)rx, tr, size))
		ret = -EFAULT;
out:
	kfree(tr);
	return ret;
}

/* Microchip SST eeprom shared by the sensor module (downstream opcodes). */
#define SST_PAGE_PROGRAM	0x02
#define SST_READ		0x03
#define SST_WRDI		0x04
#define SST_RDSR		0x05
#define SST_WREN		0x06
#define SST_CHIP_ERASE		0x60
#define SST_SECTOR_ERASE	0xD7
#define SST_BLOCK_ERASE		0xD8
#define SST_ADDR_SIZE		3
#define SST_RW_OFFSET		4
#define SST_PAGE_LIMIT		256
#define SST_MAX_RETRY		100

static void et713_eeprom_finish(struct et713 *et)
{
	if (!et->reset)
		return;
	gpiod_set_value(et->reset, 1);
	usleep_range(1050, 1100);
	gpiod_set_value(et->reset, 0);
}

static int et713_eeprom_ctrl(struct et713 *et, u8 op)
{
	return et713_xfer(et, &op, &op, 1);
}

static int et713_eeprom_rdsr(struct et713 *et, u8 *status)
{
	u8 buf[2] = { SST_RDSR, 0x00 };
	int ret = et713_xfer(et, buf, buf, 2);

	if (!ret)
		*status = buf[1];
	return ret;
}

static int et713_eeprom_rdsr_user(struct et713 *et, u8 *dst)
{
	u8 status;
	int ret = et713_eeprom_rdsr(et, &status);

	if (!ret && copy_to_user((u8 __user *)(uintptr_t)dst, &status, 1))
		ret = -EFAULT;
	return ret;
}

static int et713_eeprom_cmd(struct et713 *et, u8 op,
			    struct egis_ioc_transfer *ioc)
{
	u8 *buf;
	int ret;

	if (ioc->len > SST_PAGE_LIMIT)
		return -EINVAL;
	buf = kzalloc((size_t)ioc->len + 1, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (copy_from_user(buf + 1, (const u8 __user *)(uintptr_t)ioc->tx_buf,
			   ioc->len)) {
		ret = -EFAULT;
		goto out;
	}
	buf[0] = op;
	ret = et713_xfer(et, buf, NULL, (size_t)ioc->len + 1);
out:
	kfree(buf);
	return ret;
}

static int et713_eeprom_read(struct et713 *et, bool high_speed,
			     struct egis_ioc_transfer *ioc)
{
	size_t xlen = (size_t)ioc->len + SST_RW_OFFSET;
	u8 addr[SST_ADDR_SIZE];
	u8 *buf;
	int ret;

	if (ioc->len > ET713_MAX_BULK)
		return -EINVAL;
	if (copy_from_user(addr, (const u8 __user *)(uintptr_t)ioc->tx_buf,
			   SST_ADDR_SIZE))
		return -EFAULT;
	if (xlen >= LARGE_SPI_TRANSFER_BUFFER && xlen % DIVISION_OF_IMAGE)
		xlen += DIVISION_OF_IMAGE - (xlen % DIVISION_OF_IMAGE);
	buf = kzalloc(xlen + (high_speed ? 1 : 0), GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf[0] = SST_READ;
	memcpy(buf + 1, addr, SST_ADDR_SIZE);
	ret = et713_xfer(et, buf, buf, xlen);
	if (!ret && copy_to_user((u8 __user *)(uintptr_t)ioc->rx_buf,
				 buf + SST_RW_OFFSET + (high_speed ? 1 : 0),
				 ioc->len))
		ret = -EFAULT;
	kfree(buf);
	return ret;
}

static int et713_eeprom_poll(struct et713 *et)
{
	u8 status = 0;
	int ret, retries = 0;

	do {
		usleep_range(500, 1000);
		ret = et713_eeprom_rdsr(et, &status);
		et713_eeprom_finish(et);
		if (ret)
			return ret;
	} while ((status & 0x01) && ++retries <= SST_MAX_RETRY);
	return 0;
}

static int et713_eeprom_write_non_tz(struct et713 *et,
				     struct egis_ioc_transfer *ioc)
{
	u32 addr, pages, idx = 0, done;
	u8 *buf = NULL, *data = NULL;
	int ret;

	if (ioc->len <= SST_ADDR_SIZE || ioc->len > ET713_MAX_BULK)
		return -EINVAL;
	data = kzalloc(ioc->len, GFP_KERNEL);
	buf = kzalloc(SST_RW_OFFSET + SST_PAGE_LIMIT, GFP_KERNEL);
	if (!data || !buf) {
		ret = -ENOMEM;
		goto out;
	}
	if (copy_from_user(data, (const u8 __user *)(uintptr_t)ioc->tx_buf,
			   ioc->len)) {
		ret = -EFAULT;
		goto out;
	}
	addr = (data[0] << 16) + (data[1] << 8) + data[2];
	pages = DIV_ROUND_UP(ioc->len - SST_ADDR_SIZE, SST_PAGE_LIMIT);

	et713_eeprom_finish(et);
	ret = et713_eeprom_ctrl(et, SST_WREN);
	if (ret)
		goto out;
	et713_eeprom_finish(et);
	ret = et713_eeprom_ctrl(et, SST_CHIP_ERASE);
	if (ret)
		goto out;
	et713_eeprom_finish(et);
	ret = et713_eeprom_poll(et);
	if (ret)
		goto out;
	ret = et713_eeprom_ctrl(et, SST_WRDI);
	if (ret)
		goto out;
	et713_eeprom_finish(et);

	while (idx < pages) {
		size_t cur;

		et713_eeprom_finish(et);
		ret = et713_eeprom_ctrl(et, SST_WREN);
		if (ret)
			goto out;
		et713_eeprom_finish(et);

		done = SST_ADDR_SIZE + idx * SST_PAGE_LIMIT;
		cur = min_t(size_t, SST_PAGE_LIMIT, ioc->len - done);
		buf[0] = SST_PAGE_PROGRAM;
		buf[1] = (addr & 0xff0000) >> 16;
		buf[2] = (addr & 0x00ff00) >> 8;
		buf[3] = addr & 0xff;
		memcpy(buf + SST_RW_OFFSET, data + done, cur);
		ret = et713_xfer(et, buf, NULL, SST_RW_OFFSET + cur);
		et713_eeprom_finish(et);
		if (ret)
			goto out;
		ret = et713_eeprom_poll(et);
		if (ret)
			goto out;
		ret = et713_eeprom_ctrl(et, SST_WRDI);
		if (ret)
			goto out;
		et713_eeprom_finish(et);
		addr += SST_PAGE_LIMIT;
		idx++;
	}
out:
	if (et->reset)
		gpiod_set_value(et->reset, 1);
	kfree(buf);
	kfree(data);
	return ret;
}

static void et713_reset(struct et713 *et)
{
	if (!et->reset)
		return;
	gpiod_set_value(et->reset, 0);
	usleep_range(1050, 1100);
	gpiod_set_value(et->reset, 1);
}

static int et713_power(struct et713 *et, int status)
{
	int ret = 0;

	if (status != 0 && status != 1)
		return -EINVAL;
	if (et->powered == status)
		return 0;
	if (status) {
		if (et->vdd) {
			ret = regulator_enable(et->vdd);
			if (ret)
				return ret;
		}
		usleep_range(2100, 2100);
		if (et->reset) {
			gpiod_set_value(et->reset, 1);
			usleep_range(1100, 1150);
		}
		if (et->drdy)
			gpiod_direction_output(et->drdy, 0);
	} else {
		if (et->reset)
			gpiod_set_value(et->reset, 0);
		if (et->vdd)
			regulator_disable(et->vdd);
	}
	et->powered = status;
	return 0;
}

static irqreturn_t et713_irq(int irq, void *dev_id)
{
	struct et713 *et = dev_id;

	et->int_count++;
	et->finger_on = true;
	wake_up_interruptible(&et->wq);
	return IRQ_HANDLED;
}

static int et713_irq_init(struct et713 *et, unsigned int flags)
{
	int ret;

	if (!et->drdy)
		return -ENODEV;
	if (et->irq_on)
		return 0;
	et->drdy_irq = gpiod_to_irq(et->drdy);
	if (et->drdy_irq < 0)
		return et->drdy_irq;
	et->finger_on = false;
	et->int_count = 0;
	ret = request_irq(et->drdy_irq, et713_irq, flags, "et713", et);
	if (ret)
		return ret;
	enable_irq_wake(et->drdy_irq);
	et->irq_on = true;
	return 0;
}

static void et713_irq_free(struct et713 *et)
{
	if (!et->irq_on)
		return;
	disable_irq_wake(et->drdy_irq);
	free_irq(et->drdy_irq, et);
	et->irq_on = false;
	et->finger_on = false;
	et->int_count = 0;
}

static __poll_t et713_poll(struct file *filp, struct poll_table_struct *wait)
{
	struct et713 *et = filp->private_data;
	unsigned int mask = 0;

	if (!et->finger_on)
		poll_wait(filp, &et->wq, wait);
	if (et->finger_on) {
		mask |= POLLIN | POLLRDNORM;
		et->finger_on = false;
	}
	return mask;
}

static long et713_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct et713 *et = filp->private_data;
	struct egis_ioc_transfer *ioc;
	size_t tmp;
	int ret;

	if (_IOC_TYPE(cmd) != EGIS_IOC_MAGIC)
		return -ENOTTY;
	if (_IOC_NR(cmd) != _IOC_NR(EGIS_IOC_MESSAGE(0)) ||
	    _IOC_DIR(cmd) != _IOC_WRITE)
		return -ENOTTY;

	tmp = _IOC_SIZE(cmd);
	if (!tmp || tmp % sizeof(*ioc))
		return -EINVAL;
	ioc = kmalloc(tmp, GFP_KERNEL);
	if (!ioc)
		return -ENOMEM;
	if (__copy_from_user(ioc, (void __user *)arg, tmp)) {
		ret = -EFAULT;
		goto out;
	}

	mutex_lock(&et->lock);
	switch (ioc->opcode) {
	case FP_REGISTER_READ:
		ret = et713_io_read_register(et, ioc->tx_buf, ioc->rx_buf);
		break;
	case FP_REGISTER_BREAD:
		ret = et713_io_burst(et, true, false, ioc);
		break;
	case FP_REGISTER_BREAD_BACKWARD:
		ret = et713_io_burst(et, true, true, ioc);
		break;
	case FP_REGISTER_WRITE:
		ret = et713_io_write_register(et, ioc->tx_buf);
		break;
	case FP_REGISTER_BWRITE:
		ret = et713_io_burst(et, false, false, ioc);
		break;
	case FP_REGISTER_BWRITE_BACKWARD:
		ret = et713_io_burst(et, false, true, ioc);
		break;
	case FP_GET_IMG:
		ret = et713_bulk(et, OP_FB_R, true,
				 (void __user *)(uintptr_t)ioc->rx_buf, ioc->len);
		break;
	case FP_WRITE_IMG:
		ret = et713_bulk(et, OP_FB_W, false,
				 (void __user *)(uintptr_t)ioc->tx_buf, ioc->len);
		break;
	case FP_GET_HSTG:
		ret = et713_bulk(et, OP_HSTG_R, true,
				 (void __user *)(uintptr_t)ioc->rx_buf, ioc->len);
		break;
	case FP_CIS_REGISTER_READ:
		ret = et713_io_read_cis_register(et, ioc->tx_buf, ioc->rx_buf);
		break;
	case FP_CIS_REGISTER_WRITE:
		ret = et713_io_write_cis_register(et, ioc->tx_buf);
		break;
	case FP_CIS_PRE_CAPTURE:
		ret = et713_io_pre_capture(et);
		break;
	case FP_GET_CIS_FRAME:
		ret = et713_io_get_cis_frame(et, ioc->rx_buf, ioc->len);
		break;
	case FP_TRANSFER_COMMAND:
		ret = et713_io_transfer_command(et, ioc->tx_buf, ioc->rx_buf,
						ioc->len);
		break;
	case FP_EEPROM_READ:
		ret = et713_eeprom_read(et, false, ioc);
		break;
	case FP_EEPROM_HIGH_SPEED_READ:
		ret = et713_eeprom_read(et, true, ioc);
		break;
	case FP_EEPROM_WRITE:
		ret = et713_eeprom_cmd(et, SST_PAGE_PROGRAM, ioc);
		break;
	case FP_EEPROM_CHIP_ERASE:
		ret = et713_eeprom_ctrl(et, SST_CHIP_ERASE);
		break;
	case FP_EEPROM_SECTOR_ERASE:
		ret = et713_eeprom_cmd(et, SST_SECTOR_ERASE, ioc);
		break;
	case FP_EEPROM_BLOCK_ERASE:
		ret = et713_eeprom_cmd(et, SST_BLOCK_ERASE, ioc);
		break;
	case FP_EEPROM_WREN:
		ret = et713_eeprom_ctrl(et, SST_WREN);
		break;
	case FP_EEPROM_WRDI:
		ret = et713_eeprom_ctrl(et, SST_WRDI);
		break;
	case FP_EEPROM_RSDR:
		ret = et713_eeprom_rdsr_user(et, ioc->rx_buf);
		break;
	case FP_EEPROM_WRITE_IN_NON_TZ:
		ret = et713_eeprom_write_non_tz(et, ioc);
		break;
	case FP_SENSOR_RESET:
		et713_reset(et);
		ret = 0;
		break;
	case FP_RESET_CONTROL:
		if (et->reset)
			gpiod_set_value(et->reset, ioc->len);
		ret = 0;
		break;
	case FP_POWER_CONTROL:
		ret = et713_power(et, ioc->len);
		break;
	case FP_SET_SPI_CLOCK:
		et->spi->max_speed_hz = ioc->speed_hz;
		ret = 0;
		break;
	case INT_TRIGGER_INIT:
		ret = et713_irq_init(et, ioc->pad[0]);
		break;
	case INT_TRIGGER_CLOSE:
		et713_irq_free(et);
		ret = 0;
		break;
	case INT_TRIGGER_ABORT:
		wake_up_interruptible(&et->wq);
		ret = 0;
		break;
	case FP_SENSOR_ORIENT:
		ret = put_user((u8)et->orient,
			       (u8 __user *)(uintptr_t)ioc->rx_buf) ? -EFAULT : 0;
		break;
	case FP_SPI_VALUE:
		et->spi_value = ioc->len;
		ret = 0;
		break;
	case FP_DISABLE_SPI_CLOCK:
	case FP_CPU_SPEEDUP:
	case FP_SET_LOCKSCREEN:
	case FP_SET_WAKE_UP_SIGNAL:
		ret = 0;
		break;
	case FP_SET_SENSOR_TYPE:
		if ((int)ioc->len >= -2 && (int)ioc->len < 10)
			et->sensor_type = (int)ioc->len;
		else
			et->sensor_type = -1;
		ret = 0;
		break;
	case FP_MODEL_INFO:
		ret = copy_to_user((u8 __user *)(uintptr_t)ioc->rx_buf,
				   et->model_info, 10) ? -EFAULT : 0;
		break;
	case FP_IOCTL_RESERVED_01:
	case FP_IOCTL_RESERVED_02:
		ret = 0;
		break;
	default:
		ret = -EFAULT;
		break;
	}
	mutex_unlock(&et->lock);
out:
	kfree(ioc);
	return ret;
}

#ifdef CONFIG_COMPAT
static long et713_compat_ioctl(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	return et713_ioctl(filp, cmd, (unsigned long)compat_ptr(arg));
}
#else
#define et713_compat_ioctl NULL
#endif

static int et713_open(struct inode *inode, struct file *filp)
{
	struct miscdevice *misc = filp->private_data;
	struct et713 *et = dev_get_drvdata(misc->parent);

	filp->private_data = et;
	return nonseekable_open(inode, filp);
}

static const struct file_operations et713_fops = {
	.owner		= THIS_MODULE,
	.open		= et713_open,
	.unlocked_ioctl	= et713_ioctl,
	.compat_ioctl	= et713_compat_ioctl,
	.poll		= et713_poll,
	.llseek		= noop_llseek,
};


static ssize_t et713_fp_type_check_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct et713 *et = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", et->sensor_type);
}
static DEVICE_ATTR(type_check, 0444, et713_fp_type_check_show, NULL);

static ssize_t et713_fp_vendor_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "EGISTEC\n");
}
static DEVICE_ATTR(vendor, 0444, et713_fp_vendor_show, NULL);

static ssize_t et713_fp_name_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "ET713\n");
}
static DEVICE_ATTR(name, 0444, et713_fp_name_show, NULL);

static ssize_t et713_fp_adm_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "1\n");
}
static DEVICE_ATTR(adm, 0444, et713_fp_adm_show, NULL);

static ssize_t et713_fp_position_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf,
		"14.42,0.00,9.10,9.10,14.80,14.80,12.00,12.00,5.00\n");
}
static DEVICE_ATTR(position, 0444, et713_fp_position_show, NULL);

static ssize_t et713_fp_rb_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "555,-1,-1\n");
}
static DEVICE_ATTR(rb, 0444, et713_fp_rb_show, NULL);

static ssize_t et713_fp_bfs_values_show(struct device *dev,
					struct device_attribute *attr, char *buf)
{
	struct et713 *et = dev_get_drvdata(dev);

	return sysfs_emit(buf, "\"FP_SPICLK\":\"%u\"\n",
			  et && et->spi ? et->spi->max_speed_hz : ET713_SLOW_HZ);
}
static DEVICE_ATTR(bfs_values, 0444, et713_fp_bfs_values_show, NULL);

static struct device_attribute *et713_fp_attrs[] = {
	&dev_attr_type_check,
	&dev_attr_vendor,
	&dev_attr_name,
	&dev_attr_adm,
	&dev_attr_position,
	&dev_attr_rb,
	&dev_attr_bfs_values,
	NULL,
};

static void et713_free_legacy_gpio(void *data)
{
	gpio_free(*(int *)data);
}

/*
 * Stock DT (and an ABL-merged r06 overlay) names the pins with raw
 * etspi-*Pin phandles instead of *-gpios; fall back to those numbers.
 */
static struct gpio_desc *et713_get_gpio(struct device *dev, const char *name,
					const char *legacy, enum gpiod_flags flags)
{
	struct gpio_desc *desc;
	int gpio, ret;
	int *owned;

	desc = devm_gpiod_get_optional(dev, name, flags);
	if (IS_ERR(desc))
		return desc;
	if (desc || !dev->of_node)
		return desc;

	gpio = of_get_named_gpio(dev->of_node, legacy, 0);
	if (gpio < 0)
		return NULL;
	ret = gpio_request(gpio, dev_name(dev));
	if (ret)
		return ERR_PTR(ret);
	owned = devm_kzalloc(dev, sizeof(*owned), GFP_KERNEL);
	if (!owned) {
		gpio_free(gpio);
		return ERR_PTR(-ENOMEM);
	}
	*owned = gpio;
	ret = devm_add_action_or_reset(dev, et713_free_legacy_gpio, owned);
	if (ret)
		return ERR_PTR(ret);
	if (flags == GPIOD_OUT_LOW)
		ret = gpio_direction_output(gpio, 0);
	else
		ret = gpio_direction_input(gpio);
	if (ret)
		return ERR_PTR(ret);
	return gpio_to_desc(gpio);
}

static struct class *et713_fp_class;

static int et713_probe(struct spi_device *spi)
{
	struct device *dev = &spi->dev;
	struct et713 *et;
	const char *model = "A715";
	int ret;

	et = devm_kzalloc(dev, sizeof(*et), GFP_KERNEL);
	if (!et)
		return -ENOMEM;

	et->reset = et713_get_gpio(dev, "reset", "etspi-sleepPin",
				   GPIOD_OUT_LOW);
	if (IS_ERR(et->reset))
		return PTR_ERR(et->reset);
	et->drdy = et713_get_gpio(dev, "drdy", "etspi-drdyPin", GPIOD_IN);
	if (IS_ERR(et->drdy))
		return PTR_ERR(et->drdy);

	et->vdd = devm_regulator_get_optional(dev, "vdd");
	if (IS_ERR(et->vdd)) {
		if (PTR_ERR(et->vdd) != -ENODEV)
			return PTR_ERR(et->vdd);
		et->vdd = NULL;
	} else {
		regulator_set_load(et->vdd, 100000);
	}

	if (of_property_read_u32(dev->of_node, "egis,orient", &et->orient) &&
	    of_property_read_u32(dev->of_node, "etspi-orient", &et->orient))
		et->orient = 0;
	if (of_property_read_string(dev->of_node, "egis,model-info", &model) &&
	    of_property_read_string(dev->of_node, "etspi-modelinfo", &model))
		model = "A715";
	strscpy(et->model_info, model, sizeof(et->model_info));
	et->sensor_type = -1;

	et->spi = spi;
	mutex_init(&et->lock);
	init_waitqueue_head(&et->wq);
	et->buf = devm_kmalloc(dev, ET713_BUFSIZ, GFP_KERNEL);
	if (!et->buf)
		return -ENOMEM;

	spi->mode = SPI_MODE_0;
	spi->bits_per_word = 8;
	spi->max_speed_hz = ET713_SLOW_HZ;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	spi_set_drvdata(spi, et);
	dev_info(dev, "ET713 probed\n");

	et->misc.minor = MISC_DYNAMIC_MINOR;
	et->misc.name = "esfp0";
	et->misc.fops = &et713_fops;
	et->misc.parent = dev;
	ret = misc_register(&et->misc);
	if (ret)
		return ret;

	if (!et713_fp_class) {
		et713_fp_class = class_create("fingerprint");
		if (IS_ERR(et713_fp_class)) {
			ret = PTR_ERR(et713_fp_class);
			et713_fp_class = NULL;
			misc_deregister(&et->misc);
			return ret;
		}
	}
	et->fp_dev = device_create(et713_fp_class, dev, 0, et, "fingerprint");
	if (IS_ERR(et->fp_dev)) {
		ret = PTR_ERR(et->fp_dev);
		et->fp_dev = NULL;
		misc_deregister(&et->misc);
		return ret;
	}
	{
		int i;

		for (i = 0; et713_fp_attrs[i]; i++)
			device_create_file(et->fp_dev, et713_fp_attrs[i]);
	}

	return 0;
}

static void et713_remove(struct spi_device *spi)
{
	struct et713 *et = spi_get_drvdata(spi);
	int i;

	if (et->fp_dev) {
		for (i = 0; et713_fp_attrs[i]; i++)
			device_remove_file(et->fp_dev, et713_fp_attrs[i]);
		device_destroy(et713_fp_class, et->fp_dev->devt);
		et->fp_dev = NULL;
	}
	misc_deregister(&et->misc);
	et713_irq_free(et);
	et713_power(et, 0);
}

static const struct of_device_id et713_of_match[] = {
	{ .compatible = "egis,et713" },
	/* Stock name; also what an ABL-merged r06 overlay provides. */
	{ .compatible = "etspi,et7xx" },
	{}
};
MODULE_DEVICE_TABLE(of, et713_of_match);

static const struct spi_device_id et713_id[] = {
	{ "et713", 0 },
	{ "et7xx", 0 },
	{}
};
MODULE_DEVICE_TABLE(spi, et713_id);

static struct spi_driver et713_driver = {
	.driver = {
		.name = "et713",
		.of_match_table = et713_of_match,
	},
	.id_table = et713_id,
	.probe = et713_probe,
	.remove = et713_remove,
};
module_spi_driver(et713_driver);

MODULE_AUTHOR("Wang YuWei, <robert.wang@egistec.com>");
MODULE_DESCRIPTION("SPI interface for Egis ET713 fingerprint sensor");
MODULE_LICENSE("GPL");

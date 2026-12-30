// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP PN61 (P61) SPI secure element driver.
 *
 * Modernized port of downstream drivers/nfc/p61.c (Lineage/stock A71):
 * miscdevice "/dev/p61", T=1 framing, downstream ioctls preserved.
 * SPI-direct mode only: pwr-req (TLMM94 on A71) is driven here instead
 * of forwarded to the PN547 NFCC driver. DWP
 * (NFCC-routed) access arbitration is phase 2, not ported.
 *
 * Copyright (c) 2012-2014 NXP Semiconductors (original downstream driver)
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/p61.h>
#include <linux/pm_wakeup.h>
#include <linux/spi/spi.h>
#include <linux/uaccess.h>

#define P61_SOF		0xa5	/* T=1 start of frame */
#define P61_SOF_TRIES	100	/* 100 x 5 ms hunt; downstream looped forever */

struct p61_dev {
	struct spi_device *spi;
	struct miscdevice miscdev;
	struct mutex io_lock;	/* guards buf, opened and pwr state */
	unsigned char *buf;
	struct gpio_desc *pwr_req;
	struct gpio_desc *ese_det;	/* optional */
	bool opened;
	bool poll_mode;
	unsigned int state;		/* P61_STATE_* */
};

static int p61_set_pwr(struct p61_dev *p61, unsigned int arg)
{
	switch (arg) {
	case 0:	/* power off */
		gpiod_set_value_cansleep(p61->pwr_req, 0);
		msleep(60);
		p61->state = P61_STATE_IDLE;
		break;
	case 1:	/* power on */
	case 3:	/* prio session: same as 1 without DWP arbitration */
		gpiod_set_value_cansleep(p61->pwr_req, 1);
		usleep_range(10000, 10100);
		p61->state = P61_STATE_SPI;
		break;
	case 2:	/* reset pulse */
		gpiod_set_value_cansleep(p61->pwr_req, 0);
		msleep(60);
		gpiod_set_value_cansleep(p61->pwr_req, 1);
		usleep_range(10000, 10100);
		p61->state = P61_STATE_SPI;
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static int p61_xfer(struct p61_dev *p61, struct p61_ioctl_transfer *tr)
{
	struct spi_transfer t = { 0 };
	struct spi_message m;
	int ret;

	if (!tr->len || tr->len > P61_MAX_BUFFER_SIZE)
		return -EMSGSIZE;

	memset(p61->buf, 0, tr->len);
	if (tr->tx_buffer &&
	    copy_from_user(p61->buf, tr->tx_buffer, tr->len))
		return -EFAULT;

	t.tx_buf = p61->buf;
	t.rx_buf = p61->buf;
	t.len = tr->len;
	spi_message_init(&m);
	spi_message_add_tail(&t, &m);

	ret = spi_sync(p61->spi, &m);
	if (ret)
		return ret;

	if (tr->rx_buffer &&
	    copy_to_user(tr->rx_buffer, p61->buf, tr->len))
		return -EFAULT;
	return 0;
}

static int p61_open(struct inode *inode, struct file *filp)
{
	struct miscdevice *miscdev = filp->private_data;
	struct p61_dev *p61 = container_of(miscdev, struct p61_dev, miscdev);
	int ret = 0;

	mutex_lock(&p61->io_lock);
	if (p61->opened)
		ret = -EBUSY;
	else
		p61->opened = true;
	mutex_unlock(&p61->io_lock);
	if (ret)
		return ret;

	filp->private_data = p61;
	pm_stay_awake(&p61->spi->dev);
	return 0;
}

static int p61_release(struct inode *inode, struct file *filp)
{
	struct p61_dev *p61 = filp->private_data;

	pm_relax(&p61->spi->dev);
	mutex_lock(&p61->io_lock);
	p61->opened = false;
	if (p61->state == P61_STATE_SPI)
		p61_set_pwr(p61, 0);
	mutex_unlock(&p61->io_lock);
	return 0;
}

static ssize_t p61_write(struct file *filp, const char __user *buf,
			 size_t count, loff_t *offset)
{
	struct p61_dev *p61 = filp->private_data;
	int ret;

	mutex_lock(&p61->io_lock);
	if (count > P61_MAX_BUFFER_SIZE)
		count = P61_MAX_BUFFER_SIZE;
	ret = copy_from_user(p61->buf, buf, count);
	if (ret) {
		ret = -EFAULT;
	} else {
		ret = spi_write(p61->spi, p61->buf, count);
		ret = ret < 0 ? -EIO : (int)count;
	}
	mutex_unlock(&p61->io_lock);
	return ret;
}

static ssize_t p61_read(struct file *filp, char __user *buf, size_t count,
			loff_t *offset)
{
	struct p61_dev *p61 = filp->private_data;
	unsigned int len;
	int ret, tries = 0;
	unsigned char sof = 0;

	if (count < 1)
		return -EINVAL;

	mutex_lock(&p61->io_lock);

	/* Poll for T=1 SOF; IRQ mode is stored but reads always poll
	 * because the binding has no IRQ GPIO yet.
	 */
	do {
		ret = spi_read(p61->spi, &sof, 1);
		if (ret < 0)
			goto out;
		if (sof != P61_SOF)
			usleep_range(5000, 5100);
	} while (sof != P61_SOF && ++tries < P61_SOF_TRIES);
	if (sof != P61_SOF) {
		ret = -EIO;
		goto out;
	}

	memset(p61->buf, 0, P61_MAX_BUFFER_SIZE);
	p61->buf[0] = sof;
	ret = spi_read(p61->spi, p61->buf + 1, 2);	/* header */
	if (ret < 0)
		goto out;

	len = p61->buf[2];	/* payload length, LRC follows */
	if (3 + len + 1 > P61_MAX_BUFFER_SIZE) {
		ret = -EMSGSIZE;
		goto out;
	}
	ret = spi_read(p61->spi, p61->buf + 3, len + 1);
	if (ret < 0)
		goto out;

	ret = copy_to_user(buf, p61->buf, 3 + len + 1) ? -EFAULT : 4 + len;
out:
	mutex_unlock(&p61->io_lock);
	return ret;
}

static long p61_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct p61_dev *p61 = filp->private_data;
	struct p61_ioctl_transfer tr;
	unsigned int state;
	long ret = 0;

	if (_IOC_TYPE(cmd) != P61_MAGIC)
		return -ENOTTY;

	switch (cmd) {
	case P61_SET_PWR:	/* reset req; no reset gpio wired */
	case P61_SET_DBG:
	case P61_SET_SPI_CONFIG:
	case P61_ENABLE_SPI_CLK:
	case P61_DISABLE_SPI_CLK:
		/* GENI SPI core owns clocks/pins; kept as ABI no-ops. */
		break;
	case P61_SET_POLL:
		mutex_lock(&p61->io_lock);
		p61->poll_mode = !!arg;
		mutex_unlock(&p61->io_lock);
		break;
	case P61_RW_SPI_DATA:
		if (copy_from_user(&tr, (void __user *)arg, sizeof(tr)))
			return -EFAULT;
		mutex_lock(&p61->io_lock);
		ret = p61_xfer(p61, &tr);
		mutex_unlock(&p61->io_lock);
		break;
	case P61_SET_SPM_PWR:
		mutex_lock(&p61->io_lock);
		ret = p61_set_pwr(p61, arg);
		mutex_unlock(&p61->io_lock);
		break;
	case P61_GET_SPM_STATUS:
		mutex_lock(&p61->io_lock);
		state = p61->state;
		mutex_unlock(&p61->io_lock);
		if (copy_to_user((void __user *)arg, &state, sizeof(state)))
			ret = -EFAULT;
		break;
	case P61_GET_ESE_ACCESS:
		/*
		 * Downstream blocks on the NFCC DWP lock (arg = timeout ms).
		 * This driver does not implement NFCC arbitration yet.
		 */
		ret = -EOPNOTSUPP;
		break;
	case P61_SET_DWNLD_STATUS:
		ret = -EOPNOTSUPP;	/* JCOP download is DWP: phase 2 */
		break;
	default:
		ret = -ENOTTY;
	}
	return ret;
}

static const struct file_operations p61_fops = {
	.owner		= THIS_MODULE,
	.read		= p61_read,
	.write		= p61_write,
	.open		= p61_open,
	.release	= p61_release,
	.unlocked_ioctl	= p61_ioctl,
};

static int p61_probe(struct spi_device *spi)
{
	struct p61_dev *p61;
	int ret;

	p61 = devm_kzalloc(&spi->dev, sizeof(*p61), GFP_KERNEL);
	if (!p61)
		return -ENOMEM;

	p61->pwr_req = devm_gpiod_get(&spi->dev, "pwr-req", GPIOD_OUT_LOW);
	if (IS_ERR(p61->pwr_req))
		return dev_err_probe(&spi->dev, PTR_ERR(p61->pwr_req),
				     "get pwr-req gpio\n");

	p61->ese_det = devm_gpiod_get_optional(&spi->dev, "ese-det", GPIOD_IN);
	if (IS_ERR(p61->ese_det))
		return PTR_ERR(p61->ese_det);
	if (p61->ese_det && !gpiod_get_value_cansleep(p61->ese_det)) {
		dev_dbg(&spi->dev, "ese not populated\n");
		return -ENODEV;
	}

	spi->bits_per_word = 8;
	spi->mode = SPI_MODE_0;
	ret = spi_setup(spi);
	if (ret)
		return ret;

	p61->buf = devm_kzalloc(&spi->dev, P61_MAX_BUFFER_SIZE, GFP_KERNEL);
	if (!p61->buf)
		return -ENOMEM;

	mutex_init(&p61->io_lock);
	p61->spi = spi;
	p61->poll_mode = true;
	p61->state = P61_STATE_IDLE;

	p61->miscdev.minor = MISC_DYNAMIC_MINOR;
	p61->miscdev.name = "p61";
	p61->miscdev.fops = &p61_fops;
	p61->miscdev.parent = &spi->dev;

	device_init_wakeup(&spi->dev, true);
	ret = misc_register(&p61->miscdev);
	if (ret)
		return ret;

	dev_set_drvdata(&spi->dev, p61);
	return 0;
}

static void p61_remove(struct spi_device *spi)
{
	struct p61_dev *p61 = dev_get_drvdata(&spi->dev);

	misc_deregister(&p61->miscdev);
	mutex_destroy(&p61->io_lock);
}

static const struct of_device_id p61_of_match[] = {
	{ .compatible = "nxp,pn61" },
	{ }
};
MODULE_DEVICE_TABLE(of, p61_of_match);

static const struct spi_device_id p61_id[] = {
	{ "pn61", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, p61_id);

static struct spi_driver p61_driver = {
	.driver = {
		.name = "p61",
		.of_match_table = p61_of_match,
	},
	.id_table = p61_id,
	.probe = p61_probe,
	.remove = p61_remove,
};
module_spi_driver(p61_driver);

MODULE_AUTHOR("NXP Semiconductors");
MODULE_DESCRIPTION("NXP PN61 SPI secure element driver");
MODULE_LICENSE("GPL");

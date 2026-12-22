/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * UAPI for NXP PN61 (P61) SPI secure element.
 * Ioctl numbers/sizes preserved from downstream drivers/nfc/p61.h
 * (non-SN100U variant) for Android libese compatibility.
 */
#ifndef _UAPI_LINUX_P61_H
#define _UAPI_LINUX_P61_H

#include <linux/types.h>
#include <linux/ioctl.h>

#define P61_MAGIC	0xEB
#define P61_MAX_BUFFER_SIZE	258U

#define P61_SET_PWR		_IOW(P61_MAGIC, 0x01, unsigned long)
#define P61_SET_DBG		_IOW(P61_MAGIC, 0x02, unsigned long)
#define P61_SET_POLL		_IOW(P61_MAGIC, 0x03, unsigned long)
#define P61_SET_SPI_CONFIG	_IO(P61_MAGIC, 0x04)
#define P61_ENABLE_SPI_CLK	_IO(P61_MAGIC, 0x05)
#define P61_DISABLE_SPI_CLK	_IO(P61_MAGIC, 0x06)
#define P61_RW_SPI_DATA		_IOWR(P61_MAGIC, 0x07, unsigned long)
#define P61_SET_SPM_PWR		_IOW(P61_MAGIC, 0x08, unsigned int)
#define P61_GET_SPM_STATUS	_IOR(P61_MAGIC, 0x09, unsigned int)
#define P61_GET_ESE_ACCESS	_IOW(P61_MAGIC, 0x0A, unsigned int)
#define P61_SET_DWNLD_STATUS	_IOW(P61_MAGIC, 0x0B, unsigned long)

/* P61_GET_SPM_STATUS return values (subset of downstream pn547.h states). */
#define P61_STATE_IDLE		0x0100	/* eSE free to use */
#define P61_STATE_SPI		0x0400	/* eSE accessed over SPI, pwr-req asserted */

struct p61_ioctl_transfer {
	unsigned char *rx_buffer;
	unsigned char *tx_buffer;
	unsigned int len;
};

#endif /* _UAPI_LINUX_P61_H */

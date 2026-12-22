// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRAFT (lane_mstport, unbuilt, untracked): NFC/MST arbiter chardev.
 * Faithful port of linux-android/drivers/char/mst_ctrl.c (158 lines).
 * ABI: /dev/mst_ctrl via mem minor 12 mode 0666 (stock mem.c:903;
 * mainline drivers/char/mem.c minors end at 11, so 12 is free).
 * Hook: add "[12] = { "mst_ctrl", 0666, &mst_ctrl_fops, 0 }" under
 * CONFIG_MST_LDO in drivers/char/mem.c (see build-hooks patch).
 * Semantics inverted vs name: write/ioctl 1 = NFC starts -> MST off
 * (mst_ctrl_of_mst_hw_onoff(0)); 0 = NFC ends -> unlock (1).
 * Stock lines: write mst_ctrl.c:47-107, ioctl :119-150, fops :152-158.
 */
#include <linux/fs.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "mstdrv.h"

/* stock: 1-byte string incl. no NUL room for newline (mst_ctrl.c:43,60-74) */
#define MST_CTRL_CMD_LEN 1

static ssize_t mst_ctrl_write(struct file *file, const char __user *buffer,
			      size_t size, loff_t *offset)
{
	unsigned long mode;
	char *string;

	if (size == 0)
		return 0;
	pr_err(" %s\n", __func__);
	string = kmalloc(MST_CTRL_CMD_LEN + 1, GFP_KERNEL);
	if (!string) {
		pr_err("%s failed kmalloc\n", __func__);
		return 0;
	}
	if (copy_from_user(string, buffer, MST_CTRL_CMD_LEN) != 0) {
		pr_err("%s failed copy_from_user\n", __func__);
		kfree(string);
		return 0;
	}
	string[MST_CTRL_CMD_LEN] = '\0';
	if (kstrtoul(string, 0, &mode)) {
		kfree(string);
		return 0;
	}
	kfree(string);
	pr_err("id: %d\n", (int)mode);
	switch (mode) {
	case 1:
		pr_err(" %s -> Notify secure world that NFS starts.\n", __func__);
		mst_ctrl_of_mst_hw_onoff(0);
		pr_err(" %s -> nfc_status is on / mst_status is off.\n", __func__);
		break;
	case 0:
		pr_err(" %s -> Notify secure world that NFS ends.\n", __func__);
		mst_ctrl_of_mst_hw_onoff(1);
		pr_err(" %s -> nfc_status is off.\n", __func__);
		break;
	default:
		pr_err(" %s -> Invalid mst operations\n", __func__);
		break;
	}
	return size;
}

static long mst_ctrl_ioctl(struct file *filp, unsigned int cmd,
			   unsigned long arg)
{
	switch (cmd) {
	case 1:
		pr_err(" %s -> [ioctl] Notify secure world that NFS starts.\n",
		       __func__);
		mst_ctrl_of_mst_hw_onoff(0);
		pr_err(" %s -> [ioctl] nfc_status is on / mst_status is off.\n",
		       __func__);
		break;
	case 0:
		pr_err(" %s -> [ioctl] Notify secure world that NFS ends.\n",
		       __func__);
		mst_ctrl_of_mst_hw_onoff(1);
		pr_err(" %s -> [ioctl] nfc_status is off.\n", __func__);
		break;
	default:
		pr_err(" %s -> [ioctl] Invalid mst ctrl operations\n", __func__);
		return -1;
	}
	return 0;
}

const struct file_operations mst_ctrl_fops = {
	.owner = THIS_MODULE,
	.write = mst_ctrl_write,
	.unlocked_ioctl = mst_ctrl_ioctl,
};

MODULE_DESCRIPTION("MST stop control node (mainline draft skeleton)");
MODULE_LICENSE("GPL");

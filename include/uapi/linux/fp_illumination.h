/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_LINUX_FP_ILLUMINATION_H
#define _UAPI_LINUX_FP_ILLUMINATION_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define FP_ILLUMINATION_MAX_COMPATIBLE 40

struct fp_illumination_info {
	__u32 version;
	__u32 panel_width;
	__u32 panel_height;
	__u32 max_duration_ms;
	__u32 enabled;
	__u32 panel_on;
	__u8 compatible[FP_ILLUMINATION_MAX_COMPATIBLE];
};

#define FP_ILLUMINATION_GET_INFO _IOR('a', 0, struct fp_illumination_info)
#define FP_ILLUMINATION_SET _IOW('a', 1, __u32)

#endif /* _UAPI_LINUX_FP_ILLUMINATION_H */

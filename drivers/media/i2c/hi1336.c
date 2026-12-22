// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for Hynix H11336 rear ultra-wide sensor (A71).
 *
 * DRAFT (lane_camport): modeled on drivers/media/i2c/gc08a3.c structure
 * (v4l2-cci regmap, PM runtime, async subdev). Downstream names the
 * chip HYNIX_H11336 (cam_sysfs_init.c:1718) while the SM7125 OTP
 * code calls it HI1336 (hi1336_otp.h); H11336 == HI1336 is treated
 * as the same part per CAMFULL, both strings kept in log/comments
 * until the HAL harvest proves it. Chip-ID register/value and the
 * streaming init table are HAL-only (absent from every downstream
 * kernel tree checked); probe logs a sourced OTP register read as
 * the bus falsifier, streamon fails loudly. No values invented.
 */

#include <linux/clk.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/units.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/videodev2.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* OTP control register: hi1336_otp.h:16 (SENSOR_HI1336_OTP_CONTROL_REGISTER
 * 0x0A00). Chip-ID register/value: UNKNOWN (no define in any downstream
 * kernel tree; cam_sensor_util.h defines only IMX316/GW1/IMX682/GC5035). */
#define HI1336_OTP_CONTROL_REG	CCI_REG16_LE(0x0a00)

/* Bayer pattern UNKNOWN (HAL-only). */
#define HI1336_MBUS_CODE	MEDIA_BUS_FMT_SRGGB10_1X10
#define HI1336_DEFAULT_CLK_FREQ	(24 * HZ_PER_MHZ)

/*
 * OTP load setfile, verbatim register pairs from
 * hi1336_otp.h:27-415 (load_sensor_hi1336_otp_setfile_reg, WORD/WORD
 * per cam_eeprom_core.c load_hi1336_otp_setfile setting). This is the
 * OTP-read preparation sequence, NOT a streaming init table.
 * WORD value endianness follows v4l2-cci LE; verify on-device.
 */
static const struct cci_reg_sequence hi1336_otp_load[] __maybe_unused = {
	{ CCI_REG16_LE(0x0808), 0x0000 },
	{ CCI_REG16_LE(0x2000), 0x0030 },
	{ CCI_REG16_LE(0x2002), 0x0fa5 },
	{ CCI_REG16_LE(0x2004), 0x0020 },
	{ CCI_REG16_LE(0x2006), 0xc09c },
	{ CCI_REG16_LE(0x2008), 0x0064 },
	{ CCI_REG16_LE(0x200a), 0x088e },
	{ CCI_REG16_LE(0x200c), 0x01c2 },
	{ CCI_REG16_LE(0x200e), 0x00b4 },
	{ CCI_REG16_LE(0x2010), 0x4020 },
	{ CCI_REG16_LE(0x2012), 0x120b },
	{ CCI_REG16_LE(0x2014), 0x120a },
	{ CCI_REG16_LE(0x2016), 0x1209 },
	{ CCI_REG16_LE(0x2018), 0x1208 },
	{ CCI_REG16_LE(0x201a), 0x1207 },
	{ CCI_REG16_LE(0x201c), 0x1206 },
	{ CCI_REG16_LE(0x201e), 0x1205 },
	{ CCI_REG16_LE(0x2020), 0x1204 },
	{ CCI_REG16_LE(0x2022), 0x8031 },
	{ CCI_REG16_LE(0x2024), 0x000a },
	{ CCI_REG16_LE(0x2026), 0x4291 },
	{ CCI_REG16_LE(0x2028), 0x82d8 },
	{ CCI_REG16_LE(0x202a), 0x0004 },
	{ CCI_REG16_LE(0x202c), 0x411f },
	{ CCI_REG16_LE(0x202e), 0x0004 },
	{ CCI_REG16_LE(0x2030), 0x4fa1 },
	{ CCI_REG16_LE(0x2032), 0x0006 },
	{ CCI_REG16_LE(0x2034), 0x4257 },
	{ CCI_REG16_LE(0x2036), 0x82e5 },
	{ CCI_REG16_LE(0x2038), 0x4708 },
	{ CCI_REG16_LE(0x203a), 0xd038 },
	{ CCI_REG16_LE(0x203c), 0xff00 },
	{ CCI_REG16_LE(0x203e), 0x4349 },
	{ CCI_REG16_LE(0x2040), 0x4346 },
	{ CCI_REG16_LE(0x2042), 0x90b2 },
	{ CCI_REG16_LE(0x2044), 0x07d1 },
	{ CCI_REG16_LE(0x2046), 0x0b94 },
	{ CCI_REG16_LE(0x2048), 0x2806 },
	{ CCI_REG16_LE(0x204a), 0x40b2 },
	{ CCI_REG16_LE(0x204c), 0x0246 },
	{ CCI_REG16_LE(0x204e), 0x0228 },
	{ CCI_REG16_LE(0x2050), 0x40b2 },
	{ CCI_REG16_LE(0x2052), 0x09fb },
	{ CCI_REG16_LE(0x2054), 0x0232 },
	{ CCI_REG16_LE(0x2056), 0x4291 },
	{ CCI_REG16_LE(0x2058), 0x0422 },
	{ CCI_REG16_LE(0x205a), 0x0000 },
	{ CCI_REG16_LE(0x205c), 0x421f },
	{ CCI_REG16_LE(0x205e), 0x0424 },
	{ CCI_REG16_LE(0x2060), 0x812f },
	{ CCI_REG16_LE(0x2062), 0x4f81 },
	{ CCI_REG16_LE(0x2064), 0x0002 },
	{ CCI_REG16_LE(0x2066), 0x4291 },
	{ CCI_REG16_LE(0x2068), 0x8248 },
	{ CCI_REG16_LE(0x206a), 0x0008 },
	{ CCI_REG16_LE(0x206c), 0x4214 },
	{ CCI_REG16_LE(0x206e), 0x0310 },
	{ CCI_REG16_LE(0x2070), 0x421a },
	{ CCI_REG16_LE(0x2072), 0x82a0 },
	{ CCI_REG16_LE(0x2074), 0xf80a },
	{ CCI_REG16_LE(0x2076), 0x421b },
	{ CCI_REG16_LE(0x2078), 0x82a2 },
	{ CCI_REG16_LE(0x207a), 0xf80b },
	{ CCI_REG16_LE(0x207c), 0x4382 },
	{ CCI_REG16_LE(0x207e), 0x7334 },
	{ CCI_REG16_LE(0x2080), 0x0f00 },
	{ CCI_REG16_LE(0x2082), 0x7304 },
	{ CCI_REG16_LE(0x2084), 0x4192 },
	{ CCI_REG16_LE(0x2086), 0x0008 },
	{ CCI_REG16_LE(0x2088), 0x0a08 },
	{ CCI_REG16_LE(0x208a), 0x4382 },
	{ CCI_REG16_LE(0x208c), 0x040c },
	{ CCI_REG16_LE(0x208e), 0x4305 },
	{ CCI_REG16_LE(0x2090), 0x9382 },
	{ CCI_REG16_LE(0x2092), 0x7112 },
	{ CCI_REG16_LE(0x2094), 0x2001 },
	{ CCI_REG16_LE(0x2096), 0x4315 },
	{ CCI_REG16_LE(0x2098), 0x421e },
	{ CCI_REG16_LE(0x209a), 0x7100 },
	{ CCI_REG16_LE(0x209c), 0xb2f2 },
	{ CCI_REG16_LE(0x209e), 0x0261 },
	{ CCI_REG16_LE(0x20a0), 0x2406 },
	{ CCI_REG16_LE(0x20a2), 0xb3d2 },
	{ CCI_REG16_LE(0x20a4), 0x0b02 },
	{ CCI_REG16_LE(0x20a6), 0x2403 },
	{ CCI_REG16_LE(0x20a8), 0x42d2 },
	{ CCI_REG16_LE(0x20aa), 0x0809 },
	{ CCI_REG16_LE(0x20ac), 0x0b00 },
	{ CCI_REG16_LE(0x20ae), 0x40b2 },
	{ CCI_REG16_LE(0x20b0), 0x00b6 },
	{ CCI_REG16_LE(0x20b2), 0x7334 },
	{ CCI_REG16_LE(0x20b4), 0x0f00 },
	{ CCI_REG16_LE(0x20b6), 0x7304 },
	{ CCI_REG16_LE(0x20b8), 0x4482 },
	{ CCI_REG16_LE(0x20ba), 0x0a08 },
	{ CCI_REG16_LE(0x20bc), 0xb2e2 },
	{ CCI_REG16_LE(0x20be), 0x0b05 },
	{ CCI_REG16_LE(0x20c0), 0x2404 },
	{ CCI_REG16_LE(0x20c2), 0x4392 },
	{ CCI_REG16_LE(0x20c4), 0x7a0e },
	{ CCI_REG16_LE(0x20c6), 0x0800 },
	{ CCI_REG16_LE(0x20c8), 0x7a10 },
	{ CCI_REG16_LE(0x20ca), 0xf80e },
	{ CCI_REG16_LE(0x20cc), 0x93c2 },
	{ CCI_REG16_LE(0x20ce), 0x82de },
	{ CCI_REG16_LE(0x20d0), 0x2468 },
	{ CCI_REG16_LE(0x20d2), 0x9e0a },
	{ CCI_REG16_LE(0x20d4), 0x2803 },
	{ CCI_REG16_LE(0x20d6), 0x9349 },
	{ CCI_REG16_LE(0x20d8), 0x2001 },
	{ CCI_REG16_LE(0x20da), 0x4359 },
	{ CCI_REG16_LE(0x20dc), 0x9e0b },
	{ CCI_REG16_LE(0x20de), 0x2802 },
	{ CCI_REG16_LE(0x20e0), 0x9369 },
	{ CCI_REG16_LE(0x20e2), 0x245c },
	{ CCI_REG16_LE(0x20e4), 0x421f },
	{ CCI_REG16_LE(0x20e6), 0x731a },
	{ CCI_REG16_LE(0x20e8), 0xc312 },
	{ CCI_REG16_LE(0x20ea), 0x100f },
	{ CCI_REG16_LE(0x20ec), 0x4f82 },
	{ CCI_REG16_LE(0x20ee), 0x7334 },
	{ CCI_REG16_LE(0x20f0), 0x0f00 },
	{ CCI_REG16_LE(0x20f2), 0x7304 },
	{ CCI_REG16_LE(0x20f4), 0x4192 },
	{ CCI_REG16_LE(0x20f6), 0x0008 },
	{ CCI_REG16_LE(0x20f8), 0x0a08 },
	{ CCI_REG16_LE(0x20fa), 0x421e },
	{ CCI_REG16_LE(0x20fc), 0x7100 },
	{ CCI_REG16_LE(0x20fe), 0x812e },
	{ CCI_REG16_LE(0x2100), 0x425c },
	{ CCI_REG16_LE(0x2102), 0x0419 },
	{ CCI_REG16_LE(0x2104), 0x537c },
	{ CCI_REG16_LE(0x2106), 0xfe4c },
	{ CCI_REG16_LE(0x2108), 0x9305 },
	{ CCI_REG16_LE(0x210a), 0x2003 },
	{ CCI_REG16_LE(0x210c), 0x40b2 },
	{ CCI_REG16_LE(0x210e), 0x0c78 },
	{ CCI_REG16_LE(0x2110), 0x7100 },
	{ CCI_REG16_LE(0x2112), 0x421f },
	{ CCI_REG16_LE(0x2114), 0x731a },
	{ CCI_REG16_LE(0x2116), 0xc312 },
	{ CCI_REG16_LE(0x2118), 0x100f },
	{ CCI_REG16_LE(0x211a), 0x503f },
	{ CCI_REG16_LE(0x211c), 0x00b6 },
	{ CCI_REG16_LE(0x211e), 0x4f82 },
	{ CCI_REG16_LE(0x2120), 0x7334 },
	{ CCI_REG16_LE(0x2122), 0x0f00 },
	{ CCI_REG16_LE(0x2124), 0x7304 },
	{ CCI_REG16_LE(0x2126), 0x4482 },
	{ CCI_REG16_LE(0x2128), 0x0a08 },
	{ CCI_REG16_LE(0x212a), 0x9e81 },
	{ CCI_REG16_LE(0x212c), 0x0002 },
	{ CCI_REG16_LE(0x212e), 0x2814 },
	{ CCI_REG16_LE(0x2130), 0xf74c },
	{ CCI_REG16_LE(0x2132), 0x434d },
	{ CCI_REG16_LE(0x2134), 0x411f },
	{ CCI_REG16_LE(0x2136), 0x0004 },
	{ CCI_REG16_LE(0x2138), 0x4f1e },
	{ CCI_REG16_LE(0x213a), 0x0002 },
	{ CCI_REG16_LE(0x213c), 0x9381 },
	{ CCI_REG16_LE(0x213e), 0x0006 },
	{ CCI_REG16_LE(0x2140), 0x240b },
	{ CCI_REG16_LE(0x2142), 0x4e6f },
	{ CCI_REG16_LE(0x2144), 0xf74f },
	{ CCI_REG16_LE(0x2146), 0x9c4f },
	{ CCI_REG16_LE(0x2148), 0x2423 },
	{ CCI_REG16_LE(0x214a), 0x535d },
	{ CCI_REG16_LE(0x214c), 0x503e },
	{ CCI_REG16_LE(0x214e), 0x0006 },
	{ CCI_REG16_LE(0x2150), 0x4d4f },
	{ CCI_REG16_LE(0x2152), 0x911f },
	{ CCI_REG16_LE(0x2154), 0x0006 },
	{ CCI_REG16_LE(0x2156), 0x2bf5 },
	{ CCI_REG16_LE(0x2158), 0x9359 },
	{ CCI_REG16_LE(0x215a), 0x2403 },
	{ CCI_REG16_LE(0x215c), 0x9079 },
	{ CCI_REG16_LE(0x215e), 0x0003 },
	{ CCI_REG16_LE(0x2160), 0x2028 },
	{ CCI_REG16_LE(0x2162), 0x434d },
	{ CCI_REG16_LE(0x2164), 0x464f },
	{ CCI_REG16_LE(0x2166), 0x5f0f },
	{ CCI_REG16_LE(0x2168), 0x5f0f },
	{ CCI_REG16_LE(0x216a), 0x4f9f },
	{ CCI_REG16_LE(0x216c), 0x2dfc },
	{ CCI_REG16_LE(0x216e), 0x8020 },
	{ CCI_REG16_LE(0x2170), 0x4f9f },
	{ CCI_REG16_LE(0x2172), 0x2dfe },
	{ CCI_REG16_LE(0x2174), 0x8022 },
	{ CCI_REG16_LE(0x2176), 0x5356 },
	{ CCI_REG16_LE(0x2178), 0x9076 },
	{ CCI_REG16_LE(0x217a), 0x0040 },
	{ CCI_REG16_LE(0x217c), 0x2407 },
	{ CCI_REG16_LE(0x217e), 0x9076 },
	{ CCI_REG16_LE(0x2180), 0xff80 },
	{ CCI_REG16_LE(0x2182), 0x2404 },
	{ CCI_REG16_LE(0x2184), 0x535d },
	{ CCI_REG16_LE(0x2186), 0x926d },
	{ CCI_REG16_LE(0x2188), 0x2bed },
	{ CCI_REG16_LE(0x218a), 0x3c13 },
	{ CCI_REG16_LE(0x218c), 0x5359 },
	{ CCI_REG16_LE(0x218e), 0x3c11 },
	{ CCI_REG16_LE(0x2190), 0x4ea2 },
	{ CCI_REG16_LE(0x2192), 0x040c },
	{ CCI_REG16_LE(0x2194), 0x4e92 },
	{ CCI_REG16_LE(0x2196), 0x0002 },
	{ CCI_REG16_LE(0x2198), 0x040e },
	{ CCI_REG16_LE(0x219a), 0x3fde },
	{ CCI_REG16_LE(0x219c), 0x4079 },
	{ CCI_REG16_LE(0x219e), 0x0003 },
	{ CCI_REG16_LE(0x21a0), 0x3fa1 },
	{ CCI_REG16_LE(0x21a2), 0x9a0e },
	{ CCI_REG16_LE(0x21a4), 0x2803 },
	{ CCI_REG16_LE(0x21a6), 0x9349 },
	{ CCI_REG16_LE(0x21a8), 0x2001 },
	{ CCI_REG16_LE(0x21aa), 0x4359 },
	{ CCI_REG16_LE(0x21ac), 0x9b0e },
	{ CCI_REG16_LE(0x21ae), 0x2b9a },
	{ CCI_REG16_LE(0x21b0), 0x3f97 },
	{ CCI_REG16_LE(0x21b2), 0x9305 },
	{ CCI_REG16_LE(0x21b4), 0x2363 },
	{ CCI_REG16_LE(0x21b6), 0x5031 },
	{ CCI_REG16_LE(0x21b8), 0x000a },
	{ CCI_REG16_LE(0x21ba), 0x4134 },
	{ CCI_REG16_LE(0x21bc), 0x4135 },
	{ CCI_REG16_LE(0x21be), 0x4136 },
	{ CCI_REG16_LE(0x21c0), 0x4137 },
	{ CCI_REG16_LE(0x21c2), 0x4138 },
	{ CCI_REG16_LE(0x21c4), 0x4139 },
	{ CCI_REG16_LE(0x21c6), 0x413a },
	{ CCI_REG16_LE(0x21c8), 0x413b },
	{ CCI_REG16_LE(0x21ca), 0x4130 },
	{ CCI_REG16_LE(0x2ffe), 0xc114 },
	{ CCI_REG16_LE(0x322a), 0xf012 },
	{ CCI_REG16_LE(0x32a0), 0x0000 },
	{ CCI_REG16_LE(0x32a2), 0x0000 },
	{ CCI_REG16_LE(0x32a4), 0x0000 },
	{ CCI_REG16_LE(0x32b0), 0x0000 },
	{ CCI_REG16_LE(0x32c0), 0x0000 },
	{ CCI_REG16_LE(0x32c2), 0x0000 },
	{ CCI_REG16_LE(0x32c4), 0x0000 },
	{ CCI_REG16_LE(0x32c6), 0x0000 },
	{ CCI_REG16_LE(0x32c8), 0x0000 },
	{ CCI_REG16_LE(0x32ca), 0x0000 },
	{ CCI_REG16_LE(0x0a7e), 0x0100 },
	{ CCI_REG16_LE(0x3250), 0xa060 },
	{ CCI_REG16_LE(0x0600), 0x1190 },
	{ CCI_REG16_LE(0x0602), 0x0052 },
	{ CCI_REG16_LE(0x0604), 0x1008 },
	{ CCI_REG16_LE(0x0606), 0x0200 },
	{ CCI_REG16_LE(0x0616), 0x0040 },
	{ CCI_REG16_LE(0x0614), 0x0040 },
	{ CCI_REG16_LE(0x0612), 0x0040 },
	{ CCI_REG16_LE(0x0610), 0x0040 },
	{ CCI_REG16_LE(0x06b2), 0x0500 },
	{ CCI_REG16_LE(0x06b4), 0x3ff0 },
	{ CCI_REG16_LE(0x0618), 0x0a80 },
	{ CCI_REG16_LE(0x0668), 0x4303 },
	{ CCI_REG16_LE(0x06ca), 0x02cc },
	{ CCI_REG16_LE(0x066e), 0x0050 },
	{ CCI_REG16_LE(0x0670), 0x0050 },
	{ CCI_REG16_LE(0x113c), 0x0001 },
	{ CCI_REG16_LE(0x11c4), 0x1080 },
	{ CCI_REG16_LE(0x11c6), 0x0c34 },
	{ CCI_REG16_LE(0x1104), 0x0160 },
	{ CCI_REG16_LE(0x1106), 0x0138 },
	{ CCI_REG16_LE(0x110a), 0x010e },
	{ CCI_REG16_LE(0x110c), 0x021d },
	{ CCI_REG16_LE(0x110e), 0xba2e },
	{ CCI_REG16_LE(0x1110), 0x0056 },
	{ CCI_REG16_LE(0x1112), 0x00ac },
	{ CCI_REG16_LE(0x1114), 0x6907 },
	{ CCI_REG16_LE(0x1122), 0x0011 },
	{ CCI_REG16_LE(0x1124), 0x0022 },
	{ CCI_REG16_LE(0x1126), 0x2e8c },
	{ CCI_REG16_LE(0x1128), 0x0016 },
	{ CCI_REG16_LE(0x112a), 0x002b },
	{ CCI_REG16_LE(0x112c), 0x3483 },
	{ CCI_REG16_LE(0x1130), 0x0200 },
	{ CCI_REG16_LE(0x1132), 0x0200 },
	{ CCI_REG16_LE(0x1102), 0x0028 },
	{ CCI_REG16_LE(0x113e), 0x0200 },
	{ CCI_REG16_LE(0x0d00), 0x4000 },
	{ CCI_REG16_LE(0x0d02), 0x8004 },
	{ CCI_REG16_LE(0x120a), 0x0a00 },
	{ CCI_REG16_LE(0x0214), 0x0200 },
	{ CCI_REG16_LE(0x0216), 0x0200 },
	{ CCI_REG16_LE(0x0218), 0x0200 },
	{ CCI_REG16_LE(0x021a), 0x0200 },
	{ CCI_REG16_LE(0x1000), 0x0300 },
	{ CCI_REG16_LE(0x1002), 0xc319 },
	{ CCI_REG16_LE(0x105a), 0x0091 },
	{ CCI_REG16_LE(0x105c), 0x0f08 },
	{ CCI_REG16_LE(0x105e), 0x0000 },
	{ CCI_REG16_LE(0x1060), 0x3008 },
	{ CCI_REG16_LE(0x1062), 0x0000 },
	{ CCI_REG16_LE(0x0202), 0x0100 },
	{ CCI_REG16_LE(0x0b10), 0x400c },
	{ CCI_REG16_LE(0x0212), 0x0000 },
	{ CCI_REG16_LE(0x035e), 0x0701 },
	{ CCI_REG16_LE(0x040a), 0x0000 },
	{ CCI_REG16_LE(0x0420), 0x0003 },
	{ CCI_REG16_LE(0x0424), 0x0c47 },
	{ CCI_REG16_LE(0x0418), 0x1010 },
	{ CCI_REG16_LE(0x0740), 0x004f },
	{ CCI_REG16_LE(0x0354), 0x1000 },
	{ CCI_REG16_LE(0x035c), 0x0303 },
	{ CCI_REG16_LE(0x050e), 0x0000 },
	{ CCI_REG16_LE(0x0510), 0x0058 },
	{ CCI_REG16_LE(0x0512), 0x0058 },
	{ CCI_REG16_LE(0x0514), 0x0050 },
	{ CCI_REG16_LE(0x0516), 0x0048 },
	{ CCI_REG16_LE(0x0260), 0x000b },
	{ CCI_REG16_LE(0x0262), 0x0700 },
	{ CCI_REG16_LE(0x0266), 0x0007 },
	{ CCI_REG16_LE(0x0250), 0x0000 },
	{ CCI_REG16_LE(0x0258), 0x0002 },
	{ CCI_REG16_LE(0x025c), 0x0002 },
	{ CCI_REG16_LE(0x025a), 0x03e8 },
	{ CCI_REG16_LE(0x0256), 0x0100 },
	{ CCI_REG16_LE(0x0254), 0x0001 },
	{ CCI_REG16_LE(0x0440), 0x000c },
	{ CCI_REG16_LE(0x0908), 0x0003 },
	{ CCI_REG16_LE(0x0708), 0x2f00 },
	{ CCI_REG16_LE(0x0b02), 0x0000 },
	{ CCI_REG16_LE(0x3250), 0xa060 },
	{ CCI_REG16_LE(0x0730), 0x7a0f },
	{ CCI_REG16_LE(0x0732), 0xe0b0 },
	{ CCI_REG16_LE(0x0734), 0x4b0b },
	{ CCI_REG16_LE(0x0736), 0xd8b0 },
	{ CCI_REG16_LE(0x1118), 0x0006 },
	{ CCI_REG16_LE(0x1200), 0x001f },
	{ CCI_REG16_LE(0x1204), 0x1c01 },
	{ CCI_REG16_LE(0x1240), 0x0100 },
	{ CCI_REG16_LE(0x0b20), 0x8100 },
	{ CCI_REG16_LE(0x0f00), 0x0000 },
	{ CCI_REG16_LE(0x1002), 0xc319 },
	{ CCI_REG16_LE(0x1004), 0x2bab },
	{ CCI_REG16_LE(0x103e), 0x0000 },
	{ CCI_REG16_LE(0x1020), 0xc10b },
	{ CCI_REG16_LE(0x1022), 0x0a31 },
	{ CCI_REG16_LE(0x1024), 0x030b },
	{ CCI_REG16_LE(0x1026), 0x0d0f },
	{ CCI_REG16_LE(0x1028), 0x1a0e },
	{ CCI_REG16_LE(0x102a), 0x1311 },
	{ CCI_REG16_LE(0x102c), 0x2400 },
	{ CCI_REG16_LE(0x1010), 0x07d0 },
	{ CCI_REG16_LE(0x1012), 0x01aa },
	{ CCI_REG16_LE(0x1014), 0x0081 },
	{ CCI_REG16_LE(0x1016), 0x0081 },
	{ CCI_REG16_LE(0x1018), 0x0048 },
	{ CCI_REG16_LE(0x101a), 0x0081 },
	{ CCI_REG16_LE(0x1038), 0x4100 },
	{ CCI_REG16_LE(0x1042), 0x1108 },
	{ CCI_REG16_LE(0x1048), 0x0080 },
	{ CCI_REG16_LE(0x1044), 0x0100 },
	{ CCI_REG16_LE(0x1046), 0x0004 },
	{ CCI_REG16_LE(0x104c), 0x0000 },
	{ CCI_REG16_LE(0x0404), 0x0008 },
	{ CCI_REG16_LE(0x0406), 0x1087 },
	{ CCI_REG16_LE(0x0220), 0x0008 },
	{ CCI_REG16_LE(0x022a), 0x0017 },
	{ CCI_REG16_LE(0x0222), 0x0c80 },
	{ CCI_REG16_LE(0x022c), 0x0c89 },
	{ CCI_REG16_LE(0x0224), 0x002e },
	{ CCI_REG16_LE(0x022e), 0x0c61 },
	{ CCI_REG16_LE(0x0f04), 0x0008 },
	{ CCI_REG16_LE(0x0f06), 0x0000 },
	{ CCI_REG16_LE(0x023a), 0x1111 },
	{ CCI_REG16_LE(0x0234), 0x1111 },
	{ CCI_REG16_LE(0x0238), 0x1111 },
	{ CCI_REG16_LE(0x0246), 0x0020 },
	{ CCI_REG16_LE(0x020a), 0x0bb6 },
	{ CCI_REG16_LE(0x021c), 0x0008 },
	{ CCI_REG16_LE(0x0206), 0x05dc },
	{ CCI_REG16_LE(0x020e), 0x0cf4 },
	{ CCI_REG16_LE(0x0b12), 0x1070 },
	{ CCI_REG16_LE(0x0b14), 0x0c30 },
	{ CCI_REG16_LE(0x0204), 0x0000 },
	{ CCI_REG16_LE(0x041c), 0x0048 },
	{ CCI_REG16_LE(0x041e), 0x1047 },
	{ CCI_REG16_LE(0x0b04), 0x037c },
	{ CCI_REG16_LE(0x027e), 0x0100 },
	{ CCI_REG16_LE(0x0808), 0x0001 },
};

/* OTP init/finish sequences, hi1336_otp.h:418-439 (WORD/BYTE). */
static const struct cci_reg_sequence hi1336_otp_init1[] __maybe_unused = {
	{ CCI_REG8(0x0b02), 0x01 },
	{ CCI_REG8(0x0809), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
};
static const struct cci_reg_sequence hi1336_otp_init2[] __maybe_unused = {
	{ CCI_REG8(0x0260), 0x10 },
	{ CCI_REG8(0x0809), 0x01 },
	{ CCI_REG8(0x0b00), 0x01 },
};
static const struct cci_reg_sequence hi1336_otp_finish1[] __maybe_unused = {
	{ CCI_REG8(0x0809), 0x00 },
	{ CCI_REG8(0x0b00), 0x00 },
};
static const struct cci_reg_sequence hi1336_otp_finish2[] __maybe_unused = {
	{ CCI_REG8(0x0260), 0x00 },
	{ CCI_REG8(0x0809), 0x01 },
	{ CCI_REG8(0x0b00), 0x01 },
};

/* Supplies: clean dtsi sm7150-camera-sensor-a71-r00.dtsi:328-329
 * (vio pm6150_l13 1.8V, vdig s2mpb03_l2 1.05V). VANA is a tlmm GPIO
 * in DS (dtsi:343, gpio4), handled as optional "vana" gpio below;
 * MIPI_SEL (tlmm51, dtsi:344) mux ownership is unresolved and this
 * driver deliberately does not drive it. */
static const char *const hi1336_supply_names[] = {
	"vio",
	"vdig",
};

struct hi1336 {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct mutex lock;
	struct clk *xclk;
	struct regulator_bulk_data supplies[ARRAY_SIZE(hi1336_supply_names)];
	struct gpio_desc *reset_gpio;
	struct gpio_desc *vana_gpio;
	struct regmap *regmap;
};

static inline struct hi1336 *to_hi1336(struct v4l2_subdev *sd)
{
	return container_of(sd, struct hi1336, sd);
}

static int hi1336_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi1336 *hi1336 = to_hi1336(sd);
	int ret;

	/* LOS HI1336 setfile: VANA gpio first, then VDIG,VIO, MCLK,
	 * RESET release 1ms, +5ms A71 guard. MIPI_SEL (CGPIO1) step
	 * unowned on mainline (follow-up). */
	if (hi1336->vana_gpio)
		gpiod_set_value_cansleep(hi1336->vana_gpio, 1);
	usleep_range(1000, 2000);
	ret = regulator_enable(hi1336->supplies[1].consumer); /* vdig */
	if (ret)
		goto err_vana;
	usleep_range(1000, 2000);
	ret = regulator_enable(hi1336->supplies[0].consumer); /* vio */
	if (ret)
		goto err_vdig;
	ret = clk_prepare_enable(hi1336->xclk);
	if (ret)
		goto err_vio;
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(hi1336->reset_gpio, 0);
	usleep_range(1000, 2000);
	msleep(5); /* A71 guard */
	return 0;

err_vio:
	regulator_disable(hi1336->supplies[0].consumer);
err_vdig:
	regulator_disable(hi1336->supplies[1].consumer);
err_vana:
	if (hi1336->vana_gpio)
		gpiod_set_value_cansleep(hi1336->vana_gpio, 0);
	return ret;
}

static int hi1336_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct hi1336 *hi1336 = to_hi1336(sd);

	usleep_range(200, 300);
	gpiod_set_value_cansleep(hi1336->reset_gpio, 1);
	usleep_range(1000, 2000);
	clk_disable_unprepare(hi1336->xclk);
	usleep_range(1000, 2000);
	regulator_disable(hi1336->supplies[0].consumer); /* vio */
	regulator_disable(hi1336->supplies[1].consumer); /* vdig */
	if (hi1336->vana_gpio)
		gpiod_set_value_cansleep(hi1336->vana_gpio, 0);
	return 0;
}


static int hi1336_parse_fwnode(struct hi1336 *hi1336)
{
	struct fwnode_handle *endpoint;

	endpoint = fwnode_graph_get_endpoint_by_id(dev_fwnode(hi1336->dev), 0, 0,
						   FWNODE_GRAPH_ENDPOINT_NEXT);
	if (!endpoint) {
		dev_err(hi1336->dev, "endpoint node not found\n");
		return -EINVAL;
	}
	fwnode_handle_put(endpoint);
	return 0;
}

static int hi1336_identify_module(struct hi1336 *hi1336)
{
	u64 val;
	int ret;

	/* Chip-ID register UNKNOWN (HAL slave_info). Bus falsifier: read
	 * the sourced OTP control register and log it raw. */
	ret = cci_read(hi1336->regmap, HI1336_OTP_CONTROL_REG, &val, NULL);
	if (ret)
		return ret;
	dev_info(hi1336->dev, "hi1336/h11336 raw otp-control reg0x0a00=0x%llx chip-id UNKNOWN (TODO-HAL)\n",
		 val);
	return 0;
}

static int hi1336_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index > 0)
		return -EINVAL;
	code->code = HI1336_MBUS_CODE;
	return 0;
}

static int hi1336_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct hi1336 *hi1336 = to_hi1336(sd);
	int ret;

	if (!enable)
		return 0;
	ret = pm_runtime_resume_and_get(hi1336->dev);
	if (ret < 0)
		return ret;
	/* ponytail: streaming init table UNKNOWN (DS applies the HAL
	 * packet at cam_sensor_core.c cam_sensor_apply_settings). The
	 * OTP tables above are baked for the OTP reader, not for
	 * streaming. Upgrade: bake harvested init table here. */
	dev_err(hi1336->dev, "streamon blocked: init table UNKNOWN (TODO-HAL)\n");
	pm_runtime_put(hi1336->dev);
	return -EINVAL;
}

static const struct v4l2_subdev_video_ops hi1336_video_ops = {
	.s_stream = hi1336_s_stream,
};

static const struct v4l2_subdev_pad_ops hi1336_pad_ops = {
	.enum_mbus_code = hi1336_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
};

static const struct v4l2_subdev_ops hi1336_subdev_ops = {
	.video = &hi1336_video_ops,
	.pad = &hi1336_pad_ops,
};

static int hi1336_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct hi1336 *hi1336;
	unsigned int i;
	int ret;

	hi1336 = devm_kzalloc(dev, sizeof(*hi1336), GFP_KERNEL);
	if (!hi1336)
		return -ENOMEM;
	hi1336->dev = dev;
	mutex_init(&hi1336->lock);

	ret = hi1336_parse_fwnode(hi1336);
	if (ret)
		return ret;

	hi1336->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(hi1336->regmap))
		return dev_err_probe(dev, PTR_ERR(hi1336->regmap),
				     "failed to init CCI\n");

	hi1336->xclk = devm_v4l2_sensor_clk_get_legacy(dev, NULL, true,
						       HI1336_DEFAULT_CLK_FREQ);
	if (IS_ERR(hi1336->xclk))
		return dev_err_probe(dev, PTR_ERR(hi1336->xclk),
				     "failed to get xclk\n");

	for (i = 0; i < ARRAY_SIZE(hi1336_supply_names); i++)
		hi1336->supplies[i].supply = hi1336_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(hi1336_supply_names),
				      hi1336->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	hi1336->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(hi1336->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(hi1336->reset_gpio),
				     "failed to get reset gpio\n");

	hi1336->vana_gpio = devm_gpiod_get_optional(dev, "vana",
						    GPIOD_OUT_LOW);
	if (IS_ERR(hi1336->vana_gpio))
		return dev_err_probe(dev, PTR_ERR(hi1336->vana_gpio),
				     "failed to get vana gpio\n");

	v4l2_i2c_subdev_init(&hi1336->sd, client, &hi1336_subdev_ops);
	hi1336->sd.state_lock = &hi1336->lock;

	ret = hi1336_power_on(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power on\n");

	ret = hi1336_identify_module(hi1336);
	if (ret) {
		dev_err(dev, "failed to find sensor: %d\n", ret);
		hi1336_power_off(dev);
		return ret;
	}

	hi1336->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	hi1336->pad.flags = MEDIA_PAD_FL_SOURCE;
	hi1336->sd.dev = &client->dev;
	hi1336->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;

	ret = media_entity_pads_init(&hi1336->sd.entity, 1, &hi1336->pad);
	if (ret < 0)
		return dev_err_probe(dev, ret, "media entity init failed\n");

	ret = v4l2_subdev_init_finalize(&hi1336->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "subdev init failed\n");

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_idle(dev);

	ret = v4l2_async_register_subdev_sensor(&hi1336->sd);
	if (ret < 0)
		return dev_err_probe(dev, ret, "async register failed\n");
	return 0;
}

static void hi1336_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hi1336 *hi1336 = to_hi1336(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&hi1336->sd.entity);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		hi1336_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static const struct of_device_id hi1336_of_match[] = {
	{ .compatible = "hynix,hi1336" },
	{ .compatible = "hynix,h11336" },
	{ }
};
MODULE_DEVICE_TABLE(of, hi1336_of_match);

static DEFINE_RUNTIME_DEV_PM_OPS(hi1336_pm_ops,
				 hi1336_power_off,
				 hi1336_power_on,
				 NULL);

static struct i2c_driver hi1336_i2c_driver = {
	.driver = {
		.of_match_table = hi1336_of_match,
		.pm = pm_ptr(&hi1336_pm_ops),
		.name = "hi1336",
	},
	.probe = hi1336_probe,
	.remove = hi1336_remove,
};
module_i2c_driver(hi1336_i2c_driver);

MODULE_DESCRIPTION("Hynix HI1336/H11336 camera driver (A71 UW)");
MODULE_LICENSE("GPL");

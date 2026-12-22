// SPDX-License-Identifier: GPL-2.0-only
/*
 * DRAFT (lane_mstport, unbuilt, untracked): mainline adaptation skeleton
 * of linux-android/security/mstdrv/mstdrv.c (1015 lines, md5
 * 5a7533fa00792df82880f3ccbf594e8a, byte-identical in pascua28/aosp).
 *
 * Kept faithful (stock semantics / log strings / sysfs ABI):
 *  - compatible "sec-mst", class "mstldo", dev "mst_drv" (mstdrv.c:192,207,860)
 *  - attrs transmit(0770) store cmds '0'..'5', support(0444) (mstdrv.c:52-57,192,860)
 *  - strap PM6150L4=0: only support attr, probe fails (mstdrv.c:875-919)
 *  - pwr TLMM5 output-low at probe (mstdrv.c:785-803); data/en never
 *    requested by kernel (DT-only, TZ/vendor drives them)
 *  - ON: pwr HIGH, mdelay(40) (mstdrv.c:433,466); OFF: pwr LOW,
 *    usleep_range(800,1000) (mstdrv.c:492,496)
 *  - nfc_state interlock: of_mst_hw_onoff() no-op while locked (mstdrv.c:414-417)
 *  - track cmds: ON -> TZ test -> OFF (mstdrv.c:691-715)
 *
 * Dropped vendor/out-of-tree deps (config off on stock A71 a71_defconfig
 * except LPM_DISABLE, see drafts/Kconfig.mstdrv):
 *  - linux/wakelock.h + reliability loop wakelock (mstdrv.c:191,719-720):
 *    '4'/'5' kept as loop without wakelock; pm wakeup source TODO on bench.
 *  - msm-bus SNOC boost (mstdrv.c:114-150,283-318), core_ctl_set_boost and
 *    pm_qos LPM_DISABLE block (mstdrv.c:145-148,376-385,452-462): no mainline
 *    equivalent needed for LDO correctness; perf only, UNKNOWN-binary need.
 *  - MFC_CHARGER psy hooks / wpc_det gate (mstdrv.c:65-88,360-364,661-679):
 *    CONFIG_MFC_CHARGER unset on A71; wireless-charging interlock absent.
 *  - MST_REGULATOR path (mstdrv.c:180-184,408-412): unset on A71, GPIO path.
 *  - sched_setaffinity avoid-core0 quirk (mstdrv.c:586-599): no kernel
 *    userspace-affinity syscall mainline; UNKNOWN if TZ app requires it.
 *
 * TZ waveform path (BLOCKER, proprietary binary, see report SS4):
 *  Kernel never generates MST waveform. It sends req {cmd_id,data} to
 *  TZ app "mst" (mstdrv.c:60-62,92-94,551-623): SVC_MST_ID 0x000A0000,
 *  MST_CMD_TRACK1_TEST=0xA0000, MST_CMD_TRACK2_TEST=0xA0001,
 *  req_len=8, rsp_len=8, start_app("mst",1024) lookup-or-load_fw,
 *  send, shutdown_app. rsp.status!=0 -> fail (mstdrv.c:612-615);
 *  rsp.data never read downstream -> ack payload UNKNOWN-binary.
 *  Mainline qcom_scm_qseecom_app_get_id() only finds preloaded apps
 *  (-ENOENT otherwise, drivers/firmware/qcom/qcom_scm.c:1925-1979) and
 *  qcom_qseecom.c registers only "qcom.tz.uefisecapp"
 *  (drivers/firmware/qcom/qcom_qseecom.c:86-88). No load-by-name path.
 *  => '2'/'3' need vendor "mst" tzapp preloaded/loaded out-of-band;
 *     until proven, ON/OFF ('0'/'1') is the only working half.
 */
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/firmware/qcom/qcom_tzmem.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_gpio.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

#include "mstdrv.h"

/* stock cmd bytes (mstdrv.c:52-57) */
#define CMD_MST_LDO_OFF			'0'
#define CMD_MST_LDO_ON			'1'
#define CMD_SEND_TRACK1_DATA		'2'
#define CMD_SEND_TRACK2_DATA		'3'
#define CMD_HW_RELIABILITY_TEST_START	'4'
#define CMD_HW_RELIABILITY_TEST_STOP	'5'

/* stock TZ interface (mstdrv.c:60-62,92-94,104-112) */
#define SVC_MST_ID		0x000A0000
#define MST_CREATE_CMD(x)	(SVC_MST_ID | (x))
#define MST_TA			"mst"
#define MST_TA_SBUF_SIZE	1024

enum mst_cmd_type {
	MST_CMD_TRACK1_TEST = MST_CREATE_CMD(0x00000000),
	MST_CMD_TRACK2_TEST = MST_CREATE_CMD(0x00000001),
	MST_CMD_UNKNOWN = MST_CREATE_CMD(0x7FFFFFFF),
};

struct mst_req {
	enum mst_cmd_type cmd_id;
	u32 data;
} __packed;

struct mst_rsp {
	u32 data;	/* UNKNOWN-binary payload, unread downstream */
	u32 status;	/* 0 = success (mstdrv.c:612-615) */
} __packed;

struct mst_dev {
	struct gpio_desc *pwr;		/* TLMM5, output, stock name below */
	struct gpio_desc *support;	/* PM6150L4 strap, input */
	struct qcom_tzmem_pool *tzpool;
	struct mutex transmit_lock;
	struct mutex state_lock;
	bool nfc_locked;		/* stock nfc_state (mstdrv.c:194,414) */
	bool supported;
	bool reliability_run;
	struct class *class;
	struct device *dev;
};

static struct mst_dev *g_mst;	/* mst_ctrl.c reaches us via mst_ctrl_of_mst_hw_onoff() */

/*
 * Stock DT names use singular "-gpio" (sec-mst,mst-pwr-gpio), which
 * devm_gpiod_get() ("<con>-gpios") does not match. Skeleton keeps stock
 * DT names and resolves descriptors directly; mainline binding rename
 * to mst-pwr-gpios/mst-support-gpios is the alternative (report SS3).
 */
static struct gpio_desc *mst_get_gpio(struct device *dev, const char *name,
				      enum gpiod_flags flags)
{
	struct gpio_desc *desc;

	desc = of_get_named_gpiod_flags(dev->of_node, name, 0, NULL);
	if (IS_ERR(desc))
		return desc;
	return desc;
}

static void mst_hw_onoff(struct mst_dev *m, bool on)
{
	pr_info("[MST] mst-drv : mst_power_onoff : %d\n", on);
	if (m->nfc_locked) {
		pr_info("[MST] %s : nfc_state is on!!!\n", __func__);
		return;
	}
	if (on) {
		gpiod_set_value(m->pwr, 1);
		pr_info("[MST] of_mst_hw_onoff : mst_pwr_en gets the HIGH\n");
		mdelay(40);	/* stock settle (mstdrv.c:466) */
	} else {
		gpiod_set_value(m->pwr, 0);
		pr_info("[MST] of_mst_hw_onoff : mst_pwr_en gets the LOW\n");
		usleep_range(800, 1000);
	}
}

/* Exported to drafts/mst_ctrl.c (stock: mstdrv.c:324-392). */
void mst_ctrl_of_mst_hw_onoff(bool on)
{
	struct mst_dev *m = g_mst;

	if (!m || !m->supported) {
		pr_err("MST not supported, no need to mst_ctrl control, %d\n",
		       m ? gpiod_get_value(m->support) : 0);
		return;
	}
	pr_info("[MST] mst-drv : mst_ctrl : mst_power_onoff : %d\n", on);
	mutex_lock(&m->state_lock);
	if (on) {
		/* NFC ended: unlock only (stock does not power on here). */
		m->nfc_locked = false;
		pr_info("[MST] %s : nfc_status gets back to 0(unlock)\n", __func__);
	} else {
		/* NFC started: force pwr LOW bypassing lock, then lock. */
		gpiod_set_value(m->pwr, 0);
		pr_info("[MST] %s : mst_pwr_en gets the LOW\n", __func__);
		usleep_range(800, 1000);
		m->nfc_locked = true;
		pr_info("[MST] %s : nfc_status gets 1(lock)\n", __func__);
	}
	mutex_unlock(&m->state_lock);
}
EXPORT_SYMBOL_GPL(mst_ctrl_of_mst_hw_onoff);

/*
 * TZ test-data path. Returns 0 on rsp.status==0.
 * Falsifiers: get_id -ENOENT -> "cannot get tzapp handle" log below;
 * send failure -> "failed to send cmd to qseecom" (stock strings).
 */
static int mst_transmit_tz_data(struct mst_dev *m, int track)
{
	struct mst_req *req;
	struct mst_rsp *rsp;
	u32 app_id;
	int ret;

	if (!mutex_trylock(&m->transmit_lock)) {
		pr_info("[MST] failed to acquire transmit_mutex!\n");
		return -1;
	}
	ret = qcom_scm_qseecom_app_get_id(MST_TA, &app_id);
	if (ret) {
		/* No load-by-name mainline: vendor tzapp absent/preload unproven. */
		pr_info("[MST] cannot get tzapp handle from kernel.\n");
		ret = -1;
		goto out;
	}
	req = qcom_tzmem_alloc(m->tzpool, MST_TA_SBUF_SIZE, GFP_KERNEL);
	if (!req) {
		ret = -ENOMEM;
		goto out;
	}
	rsp = (void *)req + sizeof(*req);
	memset(req, 0, sizeof(*req));
	req->cmd_id = (track == 1) ? MST_CMD_TRACK1_TEST : MST_CMD_TRACK2_TEST;
	pr_info("[MST] cmd_id = %x, req_len = %d, rsp_len = %d\n",
		req->cmd_id, (int)sizeof(*req), (int)sizeof(*rsp));
	ret = qcom_scm_qseecom_app_send(app_id, req, sizeof(*req),
					rsp, sizeof(*rsp));
	if (ret) {
		pr_info("[MST] failed to send cmd to qseecom; qsee_ret = %d.\n", ret);
		ret = -1;
	} else if (rsp->status) {
		pr_info("[MST] generate sample track data from TZ -- failed. %d\n",
			rsp->status);
		ret = -1;
	}
	qcom_tzmem_free(req);
out:
	mutex_unlock(&m->transmit_lock);
	return ret;
}

static ssize_t show_mst_drv(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct mst_dev *m = dev_get_drvdata(dev);

	return sprintf(buf, "%s\n", m->reliability_run ? "activating" : "waiting");
}

static ssize_t store_mst_drv(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct mst_dev *m = dev_get_drvdata(dev);
	char cmd[8] = { 0 };

	sscanf(buf, "%7s\n", cmd);
	switch (cmd[0]) {
	case CMD_MST_LDO_OFF:
		mst_hw_onoff(m, false);
		break;
	case CMD_MST_LDO_ON:
		mst_hw_onoff(m, true);
		break;
	case CMD_SEND_TRACK1_DATA:
		mst_hw_onoff(m, true);
		if (mst_transmit_tz_data(m, 1))
			pr_info("[MST] Send track1 data --> failed\n");
		else
			pr_info("[MST] Send track1 data --> successful\n");
		mst_hw_onoff(m, false);
		break;
	case CMD_SEND_TRACK2_DATA:
		mst_hw_onoff(m, true);
		if (mst_transmit_tz_data(m, 2))
			pr_info("[MST] Send track2 data --> failed\n");
		else
			pr_info("[MST] Send track2 data --> successful\n");
		mst_hw_onoff(m, false);
		break;
	case CMD_HW_RELIABILITY_TEST_START:
		m->reliability_run = true;
		while (m->reliability_run) {
			mst_hw_onoff(m, true);
			mdelay(10);
			if (mst_transmit_tz_data(m, 2)) {
				pr_info("[MST] Send track2 data --> failed\n");
				break;
			}
			pr_info("[MST] Send track2 data --> successful\n");
			mst_hw_onoff(m, false);
			mdelay(1000);
		}
		break;
	case CMD_HW_RELIABILITY_TEST_STOP:
		m->reliability_run = false;
		pr_info("[MST] MST escape_loop value = 1\n");
		break;
	default:
		pr_err("[MST] MST invalid value : %s\n", cmd);
		break;
	}
	return count;
}

static ssize_t show_support(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct mst_dev *m = dev_get_drvdata(dev);
	int val = gpiod_get_value(m->support);

	if (val == 1) {
		pr_err("MST_DRV]]] This device supports MST, %d\n", val);
		return sprintf(buf, "%d\n", 1);
	}
	pr_err("MST_DRV]]] This device doesn't supports MST, %d\n", val);
	return sprintf(buf, "%d\n", 0);
}

static ssize_t store_support(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	return count;
}

static DEVICE_ATTR(transmit, 0770, show_mst_drv, store_mst_drv);
static DEVICE_ATTR(support, 0444, show_support, store_support);

static int mst_probe(struct platform_device *pdev)
{
	struct qcom_tzmem_pool_config pool_cfg = { 0 };
	struct mst_dev *m;
	int ret;

	pr_info("[MST] %s init start\n", __func__);
	m = devm_kzalloc(&pdev->dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	mutex_init(&m->transmit_lock);
	mutex_init(&m->state_lock);
	platform_set_drvdata(pdev, m);

	m->support = mst_get_gpio(&pdev->dev, "sec-mst,mst-support-gpio",
				  GPIOD_IN);
	if (IS_ERR(m->support)) {
		pr_err("%s : Cannot create the gpio\n", __func__);
		return PTR_ERR(m->support);
	}
	ret = gpiod_direction_input(m->support);
	if (ret)
		return ret;
	pr_err("MST_DRV]]] gpio support_check inited\n");
	m->supported = gpiod_get_value(m->support) == 1;
	if (m->supported)
		pr_err("MST_DRV]]] This device supports MST, %d\n", 1);
	else
		pr_err("MST_DRV]]] This device doesn't supports MST, %d\n", 0);

	m->class = class_create("mstldo");
	if (IS_ERR(m->class))
		return PTR_ERR(m->class);
	m->dev = device_create(m->class, &pdev->dev, 0, m, MST_DRV_DEV);
	if (IS_ERR(m->dev)) {
		ret = PTR_ERR(m->dev);
		goto err_class;
	}
	ret = device_create_file(m->dev, &dev_attr_support);
	if (ret)
		goto err_dev;

	if (!m->supported) {
		/* Stock: support-only node, probe returns -1 (mstdrv.c:918).
		 * Skeleton returns 0 with supported=false; sysfs reads 0 and
		 * mst_ctrl stays inert. Bench falsifier is the log above. */
		g_mst = m;
		return 0;
	}

	m->pwr = mst_get_gpio(&pdev->dev, "sec-mst,mst-pwr-gpio",
			      GPIOD_OUT_LOW);
	if (IS_ERR(m->pwr)) {
		ret = PTR_ERR(m->pwr);
		goto err_dev;
	}
	ret = gpiod_direction_output(m->pwr, 0);
	if (ret)
		goto err_dev;

	pool_cfg.initial_size = SZ_4K;
	pool_cfg.policy = QCOM_TZMEM_POLICY_MULTIPLIER;
	pool_cfg.increment = 2;
	pool_cfg.max_size = SZ_256K;
	m->tzpool = devm_qcom_tzmem_pool_new(&pdev->dev, &pool_cfg);
	if (IS_ERR(m->tzpool)) {
		ret = PTR_ERR(m->tzpool);
		goto err_dev;
	}

	ret = device_create_file(m->dev, &dev_attr_transmit);
	if (ret)
		goto err_dev;

	g_mst = m;
	pr_debug("[MST] MST drv driver (%s) is initialized.\n", MST_DRV_DEV);
	return 0;

err_dev:
	device_destroy(m->class, 0);
err_class:
	class_destroy(m->class);
	return ret;
}

static void mst_remove(struct platform_device *pdev)
{
	struct mst_dev *m = platform_get_drvdata(pdev);

	if (m) {
		gpiod_set_value(m->pwr, 0);
		device_destroy(m->class, 0);
		class_destroy(m->class);
	}
	g_mst = NULL;
}

static int mst_suspend(struct device *dev)
{
	struct mst_dev *m = dev_get_drvdata(dev);

	if (m && gpiod_get_value(m->pwr) == 1)
		mst_hw_onoff(m, false);
	return 0;
}

static const struct of_device_id mst_match[] = {
	{ .compatible = "sec-mst", },
	{ }
};
MODULE_DEVICE_TABLE(of, mst_match);

static struct platform_driver mst_driver = {
	.probe = mst_probe,
	.remove = mst_remove,
	.driver = {
		.name = "mstldo",
		.of_match_table = mst_match,
		.pm = &(struct dev_pm_ops) {
			.suspend = mst_suspend,
		},
	},
};

static int __init mst_drv_init(void)
{
	int ret;

	pr_err("[MST] mst_drv_init\n");
	ret = platform_driver_register(&mst_driver);
	pr_err("[MST] MST_LDO_DRV]]] init , ret val : %d\n", ret);
	return ret;
}
late_initcall(mst_drv_init);

static void __exit mst_drv_exit(void)
{
	platform_driver_unregister(&mst_driver);
	pr_alert("[MST] mst_drv_exit\n");
}
module_exit(mst_drv_exit);

MODULE_AUTHOR("JASON KANG, j_seok.kang@samsung.com");
MODULE_DESCRIPTION("MST drv driver (mainline draft skeleton)");
MODULE_LICENSE("GPL");

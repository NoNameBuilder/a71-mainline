// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm ADSP sensors driver.
 *
 * E0 skeleton: track sensor_pd via PDR, kernel-attach it via FastRPC
 * (GAP-1), register SSC-routed sensors as IIO devices (GAP-2).
 * SNS invoke stays capture-gated: raw reads return -ENODATA until a
 * bench trace supplies handle/method/arg layout (see sns_poll).
 */

#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/qcom_fastrpc.h>
#include <linux/string.h>

#define ADSP_SENSORS_SERVICE_NAME	"tms/servreg"
#define ADSP_SENSORS_SERVICE_PATH	"msm/adsp/sensor_pd"

/* SSC-routed sensors only (SENSFULL: hub-only downstream, no AP node):
 * ICM42605 accel+gyro, AK09918 mag, STK33617 light+prox.
 * AP-direct grip/hall are NOT here (separate input/gpio-keys drivers).
 */
enum sns_sensor {
	SNS_ACCEL,
	SNS_GYRO,
	SNS_MAGN,
	SNS_LIGHT,
	SNS_PROX,
	SNS_NUM,
};

/* ponytail: RAW-LSB scale anchors only, valid if captured SNS stream
 * carries raw LSB like the direct ICM42600 tables (+/-4G, +/-250dps).
 * Replace when capture shows fused units. Mag/light/prox: no scale.
 */
#define SNS_ACCEL_SCALE_NANO	1197101
#define SNS_GYRO_SCALE_NANO	133158

struct sns_sample {
	s32 x, y, z;
	bool valid; /* set only by a captured SNS invoke path (GAP-2) */
};

struct qcom_adsp_sensors {
	struct device *dev;
	struct pdr_handle *pdr;
	struct mutex lock;
	/* Serializes attach/detach invokes (each may block up to the
	 * 10s FastRPC invoke timeout) without holding @lock, so
	 * read_raw is not stalled behind an invoke.
	 */
	struct mutex attach_lock;
	bool sensor_pd_up;
	/* Shadow of the FastRPC client's attached latch, kept in sync
	 * by this (sole) caller: set only on attach success observed
	 * while sensor_pd is still up, cleared on any detach attempt
	 * (see fastrpc detach force-clear). Guarded by @lock.
	 */
	bool sns_attached;
	struct qcom_fastrpc_client *fastrpc_client;
	struct sns_sample samples[SNS_NUM];
};

/*
 * GAP-2 wire gate. GAP-1 surface is ready:
 * qcom_fastrpc_client_invoke(client, handle, sc, args) via
 * <linux/soc/qcom/qcom_fastrpc.h>, attach already done on PDR UP.
 * No SNS handle/method constants exist in either kernel tree, so
 * calling invoke now would be fiction. Bench capture (one accel
 * open+sample libssc/hexagonrpcd session) fills handle/sc/args here
 * and sets samples[type].valid. Until then: -EOPNOTSUPP -> -ENODATA.
 */
static int qcom_adsp_sensors_sns_poll(struct qcom_adsp_sensors *adsp,
				      enum sns_sensor type)
{
	if (!adsp->fastrpc_client)
		return -ENODEV;
	if (!adsp->sensor_pd_up)
		return -ENODATA;
	(void)type;
	return -EOPNOTSUPP;
}

static int sns_sensor_from_type(enum iio_chan_type type)
{
	switch (type) {
	case IIO_ACCEL: return SNS_ACCEL;
	case IIO_ANGL_VEL: return SNS_GYRO;
	case IIO_MAGN: return SNS_MAGN;
	case IIO_LIGHT: return SNS_LIGHT;
	case IIO_PROXIMITY: return SNS_PROX;
	default: return -EINVAL;
	}
}

static int qcom_adsp_sensors_read_raw(struct iio_dev *indio_dev,
				      struct iio_chan_spec const *chan,
				      int *val, int *val2, long mask)
{
	struct qcom_adsp_sensors *adsp;
	struct sns_sample *sample;
	int type, ret;

	adsp = dev_get_drvdata(indio_dev->dev.parent);
	if (!adsp)
		return -ENODEV;
	type = sns_sensor_from_type(chan->type);
	if (type < 0)
		return type;

	switch (mask) {
	case IIO_CHAN_INFO_RAW: {
		int axis = 0;

		if (chan->type != IIO_LIGHT && chan->type != IIO_PROXIMITY) {
			switch (chan->channel2) {
			case IIO_MOD_X: axis = 0; break;
			case IIO_MOD_Y: axis = 1; break;
			case IIO_MOD_Z: axis = 2; break;
			default: return -EINVAL;
			}
		}
		guard(mutex)(&adsp->lock);
		ret = qcom_adsp_sensors_sns_poll(adsp, type);
		if (ret == -ENODEV)
			return ret;
		if (ret)
			return -ENODATA; /* IIO present, SNS wire absent */
		sample = &adsp->samples[type];
		if (!sample->valid)
			return -ENODATA;
		*val = axis == 0 ? sample->x : axis == 1 ? sample->y : sample->z;
		return IIO_VAL_INT;
	}
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ACCEL) {
			*val = 0; *val2 = SNS_ACCEL_SCALE_NANO;
			return IIO_VAL_INT_PLUS_NANO;
		}
		if (chan->type == IIO_ANGL_VEL) {
			*val = 0; *val2 = SNS_GYRO_SCALE_NANO;
			return IIO_VAL_INT_PLUS_NANO;
		}
		return -EOPNOTSUPP;
	default:
		return -EINVAL;
	}
}

static const struct iio_info qcom_adsp_sensors_iio_info = {
	.read_raw = qcom_adsp_sensors_read_raw,
};

#define SNS_3AXIS(_type, _mod) {					\
	.type = (_type),						\
	.modified = 1,							\
	.channel2 = (_mod),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
}
#define SNS_3AXIS_NOSCALE(_type, _mod) {				\
	.type = (_type),						\
	.modified = 1,							\
	.channel2 = (_mod),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
}
#define SNS_SINGLE(_type) {						\
	.type = (_type),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
}

static const struct iio_chan_spec sns_accel_channels[] = {
	SNS_3AXIS(IIO_ACCEL, IIO_MOD_X),
	SNS_3AXIS(IIO_ACCEL, IIO_MOD_Y),
	SNS_3AXIS(IIO_ACCEL, IIO_MOD_Z),
};
static const struct iio_chan_spec sns_gyro_channels[] = {
	SNS_3AXIS(IIO_ANGL_VEL, IIO_MOD_X),
	SNS_3AXIS(IIO_ANGL_VEL, IIO_MOD_Y),
	SNS_3AXIS(IIO_ANGL_VEL, IIO_MOD_Z),
};
static const struct iio_chan_spec sns_magn_channels[] = {
	SNS_3AXIS_NOSCALE(IIO_MAGN, IIO_MOD_X),
	SNS_3AXIS_NOSCALE(IIO_MAGN, IIO_MOD_Y),
	SNS_3AXIS_NOSCALE(IIO_MAGN, IIO_MOD_Z),
};
static const struct iio_chan_spec sns_light_channels[] = {
	SNS_SINGLE(IIO_LIGHT),
};
static const struct iio_chan_spec sns_prox_channels[] = {
	SNS_SINGLE(IIO_PROXIMITY),
};

static const struct {
	const char *name;
	const struct iio_chan_spec *channels;
	int num_channels;
} sns_iio_devices[SNS_NUM] = {
	[SNS_ACCEL] = { "icm42605_accel", sns_accel_channels, 3 },
	[SNS_GYRO] = { "icm42605_gyro", sns_gyro_channels, 3 },
	[SNS_MAGN] = { "ak09918_magn", sns_magn_channels, 3 },
	[SNS_LIGHT] = { "stk33617_light", sns_light_channels, 1 },
	[SNS_PROX] = { "stk33617_prox", sns_prox_channels, 1 },
};

static int qcom_adsp_sensors_register_iio(struct qcom_adsp_sensors *adsp)
{
	unsigned int i;

	for (i = 0; i < SNS_NUM; i++) {
		struct iio_dev *indio_dev;
		int ret;

		indio_dev = devm_iio_device_alloc(adsp->dev,
						  sizeof(struct sns_sample));
		if (!indio_dev)
			return -ENOMEM;
		indio_dev->info = &qcom_adsp_sensors_iio_info;
		indio_dev->name = sns_iio_devices[i].name;
		indio_dev->modes = INDIO_DIRECT_MODE;
		indio_dev->channels = sns_iio_devices[i].channels;
		indio_dev->num_channels = sns_iio_devices[i].num_channels;
		ret = devm_iio_device_register(adsp->dev, indio_dev);
		if (ret)
			return ret;
	}
	return 0;
}

/*
 * Attach sensor_pd once, if up and not already attached. Bounded:
 * a single invoke per call (the FastRPC invoke itself times out
 * after 10s); @lock is dropped before the invoke and state is
 * re-checked after, so read_raw does not stall behind it.
 * @attach_lock serializes this against detach so attach/detach
 * invokes on the same client never run concurrently.
 * Returns 0 also when there was nothing to do (already attached,
 * PD down, or no client); the dev_info/warn lines below are the
 * only record of an actual invoke attempt.
 */
static int qcom_adsp_sensors_attach_once(struct qcom_adsp_sensors *adsp)
{
	struct qcom_fastrpc_client *client;
	int ret;

	mutex_lock(&adsp->attach_lock);
	mutex_lock(&adsp->lock);
	if (!adsp->sensor_pd_up || !adsp->fastrpc_client || adsp->sns_attached) {
		mutex_unlock(&adsp->lock);
		mutex_unlock(&adsp->attach_lock);
		return 0;
	}
	client = adsp->fastrpc_client;
	mutex_unlock(&adsp->lock);

	ret = qcom_fastrpc_client_attach_sns(client);
	if (ret) {
		dev_warn(adsp->dev, "adsp-sensors: fastrpc attach sns failed (%d)\n", ret);
	} else {
		dev_info(adsp->dev, "adsp-sensors: fastrpc attach sns ok\n");
		dev_info(adsp->dev, "adsp-sensors: sns register capture pending (GAP-2)\n");
		mutex_lock(&adsp->lock);
		if (adsp->sensor_pd_up)
			adsp->sns_attached = true;
		mutex_unlock(&adsp->lock);
	}

	mutex_unlock(&adsp->attach_lock);
	return ret;
}

static void qcom_adsp_sensors_pdr_callback(int state, char *service_path,
					   void *priv)
{
	struct qcom_adsp_sensors *adsp = priv;

	if (strcmp(service_path, ADSP_SENSORS_SERVICE_PATH))
		return;

	if (state == SERVREG_SERVICE_STATE_UP) {
		guard(mutex)(&adsp->lock);
		adsp->sensor_pd_up = true;
		dev_info(adsp->dev, "adsp-sensors: sensor_pd up\n");
		/* lock scope ends before the attach invoke below */
	} else if (state == SERVREG_SERVICE_STATE_DOWN ||
		   state == SERVREG_SERVICE_STATE_EARLY_DOWN) {
		struct qcom_fastrpc_client *client;
		unsigned int i;
		int ret = 0;

		mutex_lock(&adsp->attach_lock);
		mutex_lock(&adsp->lock);
		adsp->sensor_pd_up = false;
		for (i = 0; i < SNS_NUM; i++)
			adsp->samples[i].valid = false;
		client = adsp->fastrpc_client;
		dev_info(adsp->dev, "adsp-sensors: sensor_pd down\n");
		mutex_unlock(&adsp->lock);
		/* detach invoke runs with @lock dropped */
		if (client) {
			ret = qcom_fastrpc_client_detach(client);
			/*
			 * Force-clear the shadow latch on any detach
			 * outcome: on failure the PD is going/gone, so
			 * the next UP must re-attach for real instead
			 * of hitting the stale-attach no-op in
			 * qcom_fastrpc_client_attach_sns. The FastRPC
			 * core latch is force-cleared likewise
			 * (drivers/misc/fastrpc.c detach).
			 */
			mutex_lock(&adsp->lock);
			adsp->sns_attached = false;
			mutex_unlock(&adsp->lock);
			if (ret)
				dev_warn(adsp->dev, "adsp-sensors: fastrpc detach sns failed (%d)\n", ret);
		}
		mutex_unlock(&adsp->attach_lock);
		return;
	} else {
		return;
	}

	qcom_adsp_sensors_attach_once(adsp);
}

static int qcom_adsp_sensors_probe(struct platform_device *pdev)
{
	struct qcom_adsp_sensors *adsp;
	struct pdr_service *pds;
	bool pd_up_unattached;
	int ret;

	adsp = devm_kzalloc(&pdev->dev, sizeof(*adsp), GFP_KERNEL);
	if (!adsp)
		return -ENOMEM;

	adsp->dev = &pdev->dev;
	mutex_init(&adsp->lock);
	mutex_init(&adsp->attach_lock);
	dev_set_drvdata(&pdev->dev, adsp);

	/*
	 * Allocate the FastRPC client BEFORE the PDR lookup: once the
	 * lookup is added, an async UP indication can land at any
	 * moment, and the callback must never observe a NULL client
	 * with sensor_pd_up=true and no later re-check (latched-never-
	 * attached race). The post-probe attach_once below covers any
	 * UP that still beats probe completion.
	 */
	adsp->fastrpc_client = qcom_fastrpc_client_alloc(&pdev->dev);
	if (IS_ERR(adsp->fastrpc_client)) {
		int ret = PTR_ERR(adsp->fastrpc_client);

		adsp->fastrpc_client = NULL;
		/*
		 * Session pool full (-EBUSY from fastrpc_user_create)
		 * is transient under userspace pressure, not a fatal
		 * probe error: defer and let the driver core retry
		 * when a session frees up. Other errors stay fatal.
		 * The userspace-facing -EBUSY in the ioctl path is
		 * unchanged.
		 */
		if (ret == -EBUSY)
			ret = -EPROBE_DEFER;
		return dev_err_probe(&pdev->dev, ret,
				     "adsp-sensors: fastrpc client alloc failed\n");
	}

	adsp->pdr = pdr_handle_alloc(qcom_adsp_sensors_pdr_callback, adsp);
	if (IS_ERR(adsp->pdr)) {
		qcom_fastrpc_client_free(adsp->fastrpc_client);
		adsp->fastrpc_client = NULL;
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				     "adsp-sensors: pdr_handle_alloc failed\n");
	}

	pds = pdr_add_lookup(adsp->pdr, ADSP_SENSORS_SERVICE_NAME,
			     ADSP_SENSORS_SERVICE_PATH);
	if (IS_ERR(pds)) {
		pdr_handle_release(adsp->pdr);
		adsp->pdr = NULL;
		qcom_fastrpc_client_free(adsp->fastrpc_client);
		adsp->fastrpc_client = NULL;
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				     "adsp-sensors: pdr_add_lookup failed\n");
	}

	ret = qcom_adsp_sensors_register_iio(adsp);
	if (ret) {
		pdr_handle_release(adsp->pdr);
		adsp->pdr = NULL;
		qcom_fastrpc_client_free(adsp->fastrpc_client);
		adsp->fastrpc_client = NULL;
		return dev_err_probe(&pdev->dev, ret,
				     "adsp-sensors: iio register failed\n");
	}
	dev_info(&pdev->dev, "adsp-sensors: iio registered accel gyro mag light prox (sns wire pending GAP-2)\n");

	/*
	 * Catch an UP indication that landed while probe was running
	 * (client existed, but the callback's attach may have raced
	 * IIO registration or failed): attach once here if still up
	 * and not attached. Failure is warn-only (logged in
	 * attach_once); probe still succeeds and the next UP retries.
	 */
	{
		guard(mutex)(&adsp->lock);
		pd_up_unattached = adsp->sensor_pd_up && !adsp->sns_attached;
	}
	if (pd_up_unattached)
		qcom_adsp_sensors_attach_once(adsp);

	dev_info(&pdev->dev, "adsp-sensors: waiting for sensor_pd\n");

	return 0;
}

static void qcom_adsp_sensors_remove(struct platform_device *pdev)
{
	struct qcom_adsp_sensors *adsp = dev_get_drvdata(&pdev->dev);

	/* Release PDR first (cancels pending callback work) so no
	 * callback can run against the freed FastRPC client.
	 */
	pdr_handle_release(adsp->pdr);
	qcom_fastrpc_client_free(adsp->fastrpc_client);
}

static const struct of_device_id qcom_adsp_sensors_of_match[] = {
	{ .compatible = "qcom,adsp-sensors" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_adsp_sensors_of_match);

static struct platform_driver qcom_adsp_sensors_driver = {
	.probe = qcom_adsp_sensors_probe,
	.remove = qcom_adsp_sensors_remove,
	.driver = {
		.name = "qcom-adsp-sensors",
		.of_match_table = qcom_adsp_sensors_of_match,
	},
};
module_platform_driver(qcom_adsp_sensors_driver);

MODULE_DESCRIPTION("Qualcomm ADSP sensors (E0 skeleton, GAP-2 IIO registration)");
MODULE_LICENSE("GPL");

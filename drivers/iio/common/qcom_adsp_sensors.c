// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm ADSP sensors driver.
 *
 * E0 skeleton: track the ADSP sensor protection domain via PDR only.
 * No FastRPC protocol and no IIO sensor registration yet.
 */

#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/mutex.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/string.h>

#define ADSP_SENSORS_SERVICE_NAME	"tms/servreg"
#define ADSP_SENSORS_SERVICE_PATH	"msm/adsp/sensor_pd"

struct qcom_adsp_sensors {
	struct device *dev;
	struct pdr_handle *pdr;
	struct mutex lock;
	bool sensor_pd_up;
};

static void qcom_adsp_sensors_pdr_callback(int state, char *service_path,
					   void *priv)
{
	struct qcom_adsp_sensors *adsp = priv;

	if (strcmp(service_path, ADSP_SENSORS_SERVICE_PATH))
		return;

	guard(mutex)(&adsp->lock);
	if (state == SERVREG_SERVICE_STATE_UP) {
		adsp->sensor_pd_up = true;
		dev_info(adsp->dev, "adsp-sensors: sensor_pd up\n");
	} else if (state == SERVREG_SERVICE_STATE_DOWN ||
		   state == SERVREG_SERVICE_STATE_EARLY_DOWN) {
		adsp->sensor_pd_up = false;
		dev_info(adsp->dev, "adsp-sensors: sensor_pd down\n");
	}
}

static int qcom_adsp_sensors_probe(struct platform_device *pdev)
{
	struct qcom_adsp_sensors *adsp;
	struct pdr_service *pds;

	adsp = devm_kzalloc(&pdev->dev, sizeof(*adsp), GFP_KERNEL);
	if (!adsp)
		return -ENOMEM;

	adsp->dev = &pdev->dev;
	mutex_init(&adsp->lock);
	dev_set_drvdata(&pdev->dev, adsp);

	adsp->pdr = pdr_handle_alloc(qcom_adsp_sensors_pdr_callback, adsp);
	if (IS_ERR(adsp->pdr))
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				     "adsp-sensors: pdr_handle_alloc failed\n");

	pds = pdr_add_lookup(adsp->pdr, ADSP_SENSORS_SERVICE_NAME,
			     ADSP_SENSORS_SERVICE_PATH);
	if (IS_ERR(pds)) {
		pdr_handle_release(adsp->pdr);
		adsp->pdr = NULL;
		return dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				     "adsp-sensors: pdr_add_lookup failed\n");
	}

	dev_info(&pdev->dev, "adsp-sensors: waiting for sensor_pd\n");

	return 0;
}

static void qcom_adsp_sensors_remove(struct platform_device *pdev)
{
	struct qcom_adsp_sensors *adsp = dev_get_drvdata(&pdev->dev);

	pdr_handle_release(adsp->pdr);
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

MODULE_DESCRIPTION("Qualcomm ADSP sensors (E0 skeleton)");
MODULE_LICENSE("GPL");

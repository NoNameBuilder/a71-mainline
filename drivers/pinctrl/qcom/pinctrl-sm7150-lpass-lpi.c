// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2016-2019, The Linux Foundation. All rights reserved.
 * Copyright (c) 2020, 2023 Linaro Ltd.
 */

#include <linux/gpio/driver.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "pinctrl-lpass-lpi.h"

enum lpass_lpi_functions {
	LPI_MUX_dmic01_clk,
	LPI_MUX_dmic01_data,
	LPI_MUX_dmic23_clk,
	LPI_MUX_dmic23_data,
	LPI_MUX_swr_rx_clk,
	LPI_MUX_swr_rx_data,
	LPI_MUX_swr_tx_clk,
	LPI_MUX_swr_tx_data,
	LPI_MUX_sec_mi2s_clk,
	LPI_MUX_sec_mi2s_ws,
	LPI_MUX_sec_mi2s_sd0,
	LPI_MUX_sec_mi2s_sd1,
	LPI_MUX_gpio,
	LPI_MUX__,
};

static const struct pinctrl_pin_desc sm7150_lpi_pins[] = {
	PINCTRL_PIN(0, "gpio0"),
	PINCTRL_PIN(1, "gpio1"),
	PINCTRL_PIN(2, "gpio2"),
	PINCTRL_PIN(3, "gpio3"),
	PINCTRL_PIN(4, "gpio4"),
	PINCTRL_PIN(5, "gpio5"),
	PINCTRL_PIN(6, "gpio6"),
	PINCTRL_PIN(7, "gpio7"),
	PINCTRL_PIN(8, "gpio8"),
	PINCTRL_PIN(9, "gpio9"),
	PINCTRL_PIN(10, "gpio10"),
	PINCTRL_PIN(11, "gpio11"),
	PINCTRL_PIN(12, "gpio12"),
	PINCTRL_PIN(13, "gpio13"),
	PINCTRL_PIN(14, "gpio14"),
	PINCTRL_PIN(15, "gpio15"),
	PINCTRL_PIN(16, "gpio16"),
	PINCTRL_PIN(17, "gpio17"),
	PINCTRL_PIN(18, "gpio18"),
	PINCTRL_PIN(19, "gpio19"),
	PINCTRL_PIN(20, "gpio20"),
	PINCTRL_PIN(21, "gpio21"),
	PINCTRL_PIN(22, "gpio22"),
	PINCTRL_PIN(23, "gpio23"),
	PINCTRL_PIN(24, "gpio24"),
	PINCTRL_PIN(25, "gpio25"),
	PINCTRL_PIN(26, "gpio26"),
	PINCTRL_PIN(27, "gpio27"),
	PINCTRL_PIN(28, "gpio28"),
	PINCTRL_PIN(29, "gpio29"),
	PINCTRL_PIN(30, "gpio30"),
	PINCTRL_PIN(31, "gpio31"),
};

static const char * const gpio_groups[] = {
	"gpio0", "gpio1", "gpio2", "gpio3", "gpio4", "gpio5", "gpio6", "gpio7",
	"gpio8", "gpio9", "gpio10", "gpio11", "gpio12", "gpio13", "gpio14",
	"gpio15", "gpio16", "gpio17", "gpio18", "gpio19", "gpio20", "gpio21",
	"gpio22", "gpio23", "gpio24", "gpio25", "gpio26", "gpio27", "gpio28",
	"gpio29", "gpio30", "gpio31",
};

static const char * const dmic01_clk_groups[] = { "gpio26" };
static const char * const dmic01_data_groups[] = { "gpio27" };
static const char * const dmic23_clk_groups[] = { "gpio28" };
static const char * const dmic23_data_groups[] = { "gpio29" };
static const char * const swr_rx_clk_groups[] = { "gpio21" };
static const char * const swr_rx_data_groups[] = { "gpio22", "gpio23" };
static const char * const swr_tx_clk_groups[] = { "gpio18" };
static const char * const swr_tx_data_groups[] = { "gpio19", "gpio20" };
static const char * const sec_mi2s_clk_groups[] = { "gpio8" };
static const char * const sec_mi2s_ws_groups[] = { "gpio9" };
static const char * const sec_mi2s_sd0_groups[] = { "gpio10" };
static const char * const sec_mi2s_sd1_groups[] = { "gpio11" };

static const struct lpi_pingroup sm7150_groups[] = {
	LPI_PINGROUP(0, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(1, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(2, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(3, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(4, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(5, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(6, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(7, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(8, LPI_NO_SLEW, _, _, sec_mi2s_clk, _),
	LPI_PINGROUP(9, LPI_NO_SLEW, _, _, sec_mi2s_ws, _),
	LPI_PINGROUP(10, LPI_NO_SLEW, _, _, _, sec_mi2s_sd0),
	LPI_PINGROUP(11, LPI_NO_SLEW, _, sec_mi2s_sd1, _, _),
	LPI_PINGROUP(12, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(13, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(14, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(15, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(16, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(17, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(18, 0, _, swr_tx_clk, _, _),
	LPI_PINGROUP(19, 2, _, _, swr_tx_data, _),
	LPI_PINGROUP(20, 4, _, swr_tx_data, _, _),
	LPI_PINGROUP(21, 8, _, swr_rx_clk, _, _),
	LPI_PINGROUP(22, 10, _, swr_rx_data, _, _),
	LPI_PINGROUP(23, 12, _, swr_rx_data, _, _),
	LPI_PINGROUP(24, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(25, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(26, LPI_NO_SLEW, dmic01_clk, _, _, _),
	LPI_PINGROUP(27, LPI_NO_SLEW, dmic01_data, _, _, _),
	LPI_PINGROUP(28, LPI_NO_SLEW, dmic23_clk, _, _, _),
	LPI_PINGROUP(29, LPI_NO_SLEW, dmic23_data, _, _, _),
	LPI_PINGROUP(30, LPI_NO_SLEW, _, _, _, _),
	LPI_PINGROUP(31, LPI_NO_SLEW, _, _, _, _),
};

static const struct lpi_function sm7150_functions[] = {
	LPI_FUNCTION(gpio),
	LPI_FUNCTION(dmic01_clk),
	LPI_FUNCTION(dmic01_data),
	LPI_FUNCTION(dmic23_clk),
	LPI_FUNCTION(dmic23_data),
	LPI_FUNCTION(swr_rx_clk),
	LPI_FUNCTION(swr_rx_data),
	LPI_FUNCTION(swr_tx_clk),
	LPI_FUNCTION(swr_tx_data),
	LPI_FUNCTION(sec_mi2s_clk),
	LPI_FUNCTION(sec_mi2s_ws),
	LPI_FUNCTION(sec_mi2s_sd0),
	LPI_FUNCTION(sec_mi2s_sd1),
};

static const struct lpi_pinctrl_variant_data sm7150_lpi_data = {
	.pins = sm7150_lpi_pins,
	.npins = ARRAY_SIZE(sm7150_lpi_pins),
	.groups = sm7150_groups,
	.ngroups = ARRAY_SIZE(sm7150_groups),
	.functions = sm7150_functions,
	.nfunctions = ARRAY_SIZE(sm7150_functions),
	.flags = LPI_FLAG_SLEW_RATE_SAME_REG,
};

static const struct of_device_id lpi_pinctrl_of_match[] = {
	{ .compatible = "qcom,sm7150-lpass-lpi-pinctrl", .data = &sm7150_lpi_data },
	{ }
};
MODULE_DEVICE_TABLE(of, lpi_pinctrl_of_match);

static struct platform_driver lpi_pinctrl_driver = {
	.driver = {
		.name = "qcom-sm7150-lpass-lpi-pinctrl",
		.of_match_table = lpi_pinctrl_of_match,
		.pm = &lpi_pinctrl_pm_ops,
	},
	.probe = lpi_pinctrl_probe,
	.remove = lpi_pinctrl_remove,
};

module_platform_driver(lpi_pinctrl_driver);
MODULE_DESCRIPTION("QTI SM7150 LPI GPIO pin control driver");
MODULE_LICENSE("GPL");

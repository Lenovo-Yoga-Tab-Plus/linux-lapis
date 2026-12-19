// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2021, The Linux Foundation. All rights reserved.
 * Copyright (c) 2022, Qualcomm Innovation Center, Inc. All rights reserved.
 * Copyright (c) 2023, Linaro Limited
 */

#include <linux/clk/qcom.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#include <dt-bindings/clock/qcom,sm8650-tcsr.h>

static const struct qcom_clk_ref_desc ufs_ref = {
	.name = "tcsr_ufs_clkref_en",
	.offset = 0x31110,
};

static const struct qcom_clk_ref_desc ufs_pad = {
	.name = "tcsr_ufs_pad_clkref_en",
	.offset = 0x31104,
};

static const struct regmap_config tcsr_cc_sm8650_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = 0x3b000,
	.fast_io = true,
};

static const struct of_device_id tcsr_cc_sm8650_match_table[] = {
	{ .compatible = "qcom,milos-tcsr" },
	{ .compatible = "qcom,sm8650-tcsr" },
	{ }
};
MODULE_DEVICE_TABLE(of, tcsr_cc_sm8650_match_table);

static int tcsr_cc_sm8650_probe(struct platform_device *pdev)
{
	struct qcom_clk_ref_desc ref = ufs_ref, pad = ufs_pad;
	const struct qcom_clk_ref_desc *clks[] = {
		[TCSR_PCIE_0_CLKREF_EN] = &(const struct qcom_clk_ref_desc) {
			.name = "tcsr_pcie_0_clkref_en", .offset = 0x31100,
		},
		[TCSR_PCIE_1_CLKREF_EN] = &(const struct qcom_clk_ref_desc) {
			.name = "tcsr_pcie_1_clkref_en", .offset = 0x31114,
		},
		[TCSR_UFS_CLKREF_EN] = &ref,
		[TCSR_UFS_PAD_CLKREF_EN] = &pad,
		[TCSR_USB2_CLKREF_EN] = &(const struct qcom_clk_ref_desc) {
			.name = "tcsr_usb2_clkref_en", .offset = 0x31118,
		},
		[TCSR_USB3_CLKREF_EN] = &(const struct qcom_clk_ref_desc) {
			.name = "tcsr_usb3_clkref_en", .offset = 0x31108,
		},
	};
	static const char * const ref_supplies[] = { "vdda-ufs-qref" };
	static const char * const pad_supplies[] = { "vddp-ufs-ref-clk" };
	static const unsigned int ref_loads[] = { 64500 };
	static const unsigned int pad_loads[] = { 100 };

	if (of_device_is_compatible(pdev->dev.of_node, "qcom,milos-tcsr")) {
		ref.offset = 0x31118;
		clks[TCSR_USB2_CLKREF_EN] = NULL;
		clks[TCSR_USB3_CLKREF_EN] = NULL;
	} else {
		if (device_property_present(&pdev->dev, "vdda-ufs-qref-supply")) {
			ref.regulator_names = ref_supplies;
			ref.regulator_loads = ref_loads;
			ref.num_regulators = ARRAY_SIZE(ref_supplies);
		}
		if (device_property_present(&pdev->dev, "vddp-ufs-ref-clk-supply")) {
			pad.regulator_names = pad_supplies;
			pad.regulator_loads = pad_loads;
			pad.num_regulators = ARRAY_SIZE(pad_supplies);
		}
	}

	return qcom_clk_ref_probe(pdev, &tcsr_cc_sm8650_regmap_config,
				  clks, ARRAY_SIZE(clks));
}

static struct platform_driver tcsr_cc_sm8650_driver = {
	.probe = tcsr_cc_sm8650_probe,
	.driver = {
		.name = "tcsr_cc-sm8650",
		.of_match_table = tcsr_cc_sm8650_match_table,
	},
};

static int __init tcsr_cc_sm8650_init(void)
{
	return platform_driver_register(&tcsr_cc_sm8650_driver);
}
subsys_initcall(tcsr_cc_sm8650_init);

static void __exit tcsr_cc_sm8650_exit(void)
{
	platform_driver_unregister(&tcsr_cc_sm8650_driver);
}
module_exit(tcsr_cc_sm8650_exit);

MODULE_DESCRIPTION("QTI TCSRCC SM8650 Driver");
MODULE_LICENSE("GPL");

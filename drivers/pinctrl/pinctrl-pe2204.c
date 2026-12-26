// SPDX-License-Identifier: GPL-2.0
/*
 * Phytium PE2204 I/O Pad Multiplexing and Configuration Driver
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/kstrtox.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>

#include "pinconf.h"
#include "pinctrl-utils.h"

/*
 * Pads 0..147 cover REG0 offsets 0x0000..0x024c. Offsets 0x0008..0x001c
 * (pins 2..7) are omitted from the manual, but respond cleanly on hardware.
 */
#define PE2204_NPINS			148
#define PE2204_REG0_OFFSET(pin)		((pin) * 4)
#define PE2204_REG1_OFFSET(pin)		(0x1000 + (pin) * 4)

#define PE2204_REG0_FUNC_MASK		GENMASK(2, 0)
#define PE2204_REG0_DRIVE_MASK		GENMASK(7, 4)
#define PE2204_REG0_PULL_MASK		GENMASK(9, 8) /* fixed 45 +/- 15 kOhm */
#define  PE2204_PULL_NONE		0
#define  PE2204_PULL_DOWN		1
#define  PE2204_PULL_UP			2

#define PE2204_REG1_IN_MASK		GENMASK(6, 0)
#define  PE2204_REG1_IN_EN		BIT(0)
#define  PE2204_REG1_IN_DELAY_MASK	GENMASK(6, 1)
#define PE2204_REG1_OUT_MASK		GENMASK(14, 8)
#define  PE2204_REG1_OUT_EN		BIT(8)
#define  PE2204_REG1_OUT_DELAY_MASK	GENMASK(14, 9)

#define PE2204_DELAY_FINE_MASK		GENMASK(2, 0)
#define PE2204_DELAY_COARSE_MASK	GENMASK(5, 3)
#define PE2204_DELAY_STEPS		(FIELD_MAX(PE2204_DELAY_FINE_MASK) + 1)
#define PE2204_DELAY_FINE_PS		100
#define PE2204_DELAY_COARSE_PS		366
#define PE2204_DELAY_MAX_PS		(PE2204_DELAY_STEPS * \
					 (PE2204_DELAY_COARSE_PS + PE2204_DELAY_FINE_PS))

#define PE2204_PIN_CFG_DRIVE_STRENGTH	(PIN_CONFIG_END + 1)

static const char *const pe2204_func_names[] = {
	"func0", "func1", "func2", "func3",
	"func4", "func5", "func6", "func7",
};

struct pe2204_pinctrl {
	struct device *dev;
	void __iomem *base;
	struct pinctrl_desc desc;
	struct pinctrl_pin_desc pins[PE2204_NPINS];
	const char *group_names[PE2204_NPINS];
	char pin_names[PE2204_NPINS][8];
	raw_spinlock_t lock; /* serializes REG0/REG1 read-modify-write */
};

/* Only these pins implement REG1; unimplemented offsets stall the bus */
static bool pe2204_pin_has_reg1(unsigned int pin)
{
	return (pin >= 9 && pin <= 13) ||
	       (pin >= 22 && pin <= 25) ||
	       (pin >= 29 && pin <= 32) ||
	       (pin >= 52 && pin <= 76) ||
	       (pin >= 78 && pin <= 88) ||
	       (pin >= 90 && pin <= 96) ||
	       (pin >= 99 && pin <= 112) ||
	       (pin >= 115 && pin <= 128) ||
	       (pin >= 136 && pin <= 147);
}

static int pe2204_pin_gpio_func(unsigned int pin)
{
	if (pin == 0 || (pin >= 14 && pin <= 30) || (pin >= 34 && pin <= 36))
		return 5;
	if ((pin >= 42 && pin <= 43) || (pin >= 47 && pin <= 49) ||
	    (pin >= 55 && pin <= 108) || (pin >= 126 && pin <= 128))
		return 6;
	if ((pin >= 132 && pin <= 134) || (pin >= 137 && pin <= 139) ||
	    (pin >= 143 && pin <= 147))
		return 0;

	return -EINVAL;
}

static void pe2204_rmw(struct pe2204_pinctrl *pctl, u32 offset, u32 mask, u32 val)
{
	u32 reg;

	guard(raw_spinlock_irqsave)(&pctl->lock);
	reg = (readl(pctl->base + offset) & ~mask) | (val & mask);
	writel(reg, pctl->base + offset);
}

static int pe2204_get_groups_count(struct pinctrl_dev *pctldev)
{
	return PE2204_NPINS;
}

static const char *pe2204_get_group_name(struct pinctrl_dev *pctldev,
					 unsigned int selector)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	return pctl->pins[selector].name;
}

static int pe2204_get_group_pins(struct pinctrl_dev *pctldev,
				 unsigned int selector,
				 const unsigned int **pins,
				 unsigned int *num_pins)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	*pins = &pctl->pins[selector].number;
	*num_pins = 1;
	return 0;
}

static void pe2204_pin_dbg_show(struct pinctrl_dev *pctldev,
				struct seq_file *s, unsigned int offset)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	u32 reg0 = readl(pctl->base + PE2204_REG0_OFFSET(offset));

	seq_printf(s, "func=%lu drv=%lu pull=%lu",
		   FIELD_GET(PE2204_REG0_FUNC_MASK, reg0),
		   FIELD_GET(PE2204_REG0_DRIVE_MASK, reg0),
		   FIELD_GET(PE2204_REG0_PULL_MASK, reg0));
	if (pe2204_pin_has_reg1(offset))
		seq_printf(s, " reg1=0x%08x",
			   readl(pctl->base + PE2204_REG1_OFFSET(offset)));
}

static int pe2204_dt_subnode_to_map(struct pinctrl_dev *pctldev,
				    struct device_node *np,
				    unsigned long *seen,
				    struct pinctrl_map **map,
				    unsigned int *reserved_maps,
				    unsigned int *num_maps)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	unsigned int *pids = NULL, *pmux = NULL;
	unsigned long *configs = NULL;
	unsigned int npins = 0, nconfigs = 0, bias_count = 0, i;
	bool has_pinmux = of_property_present(np, "pinmux");
	bool has_pins = of_property_present(np, "pins");
	bool has_delay = false;
	u32 val;
	int ret;

	if (has_pinmux == has_pins)
		return -EINVAL;

	if (!of_property_read_u32(np, "phytium,drive-strength", &val) &&
	    val > FIELD_MAX(PE2204_REG0_DRIVE_MASK))
		return -EINVAL;
	if (!of_property_read_u32(np, "skew-delay-input-ps", &val) &&
	    val > PE2204_DELAY_MAX_PS)
		return -EINVAL;
	if (!of_property_read_u32(np, "skew-delay-output-ps", &val) &&
	    val > PE2204_DELAY_MAX_PS)
		return -EINVAL;

	ret = pinconf_generic_parse_dt_config(np, pctldev, &configs, &nconfigs);
	if (ret)
		return ret;

	for (i = 0; i < nconfigs; i++) {
		u32 param = pinconf_to_config_param(configs[i]);
		u32 arg = pinconf_to_config_argument(configs[i]);

		switch (param) {
		case PIN_CONFIG_BIAS_DISABLE:
			bias_count++;
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
		case PIN_CONFIG_BIAS_PULL_UP:
			if (arg > 1) {
				ret = -EINVAL;
				goto out_free;
			}
			bias_count++;
			break;
		case PE2204_PIN_CFG_DRIVE_STRENGTH:
			break;
		case PIN_CONFIG_SKEW_DELAY_INPUT_PS:
		case PIN_CONFIG_SKEW_DELAY_OUTPUT_PS:
			has_delay = true;
			break;
		default:
			ret = -EINVAL;
			goto out_free;
		}
	}

	if (bias_count > 1) {
		ret = -EINVAL;
		goto out_free;
	}

	if (has_pins) {
		struct property *prop;
		const char *pname;

		ret = of_property_count_strings(np, "pins");
		if (ret <= 0) {
			ret = ret ? ret : -EINVAL;
			goto out_free;
		}
		npins = ret;
		pids = devm_kcalloc(pctl->dev, npins, sizeof(*pids), GFP_KERNEL);
		if (!pids) {
			ret = -ENOMEM;
			goto out_free;
		}
		i = 0;
		of_property_for_each_string(np, "pins", prop, pname) {
			if (strncmp(pname, "pin", 3) ||
			    kstrtouint(pname + 3, 10, &pids[i++])) {
				ret = -EINVAL;
				goto out_free;
			}
		}
	} else {
		ret = pinconf_generic_parse_dt_pinmux(np, pctl->dev, &pids,
						      &pmux, &npins);
		if (ret)
			goto out_free;
	}

	for (i = 0; i < npins; i++) {
		unsigned int pin = pids[i];

		if (pin >= PE2204_NPINS ||
		    (pmux && pmux[i] > FIELD_MAX(PE2204_REG0_FUNC_MASK)) ||
		    test_and_set_bit(pin, seen) ||
		    (has_delay && !pe2204_pin_has_reg1(pin))) {
			ret = -EINVAL;
			goto out_free;
		}
	}

	if (!pmux && !nconfigs) {
		ret = 0;
		goto out_free;
	}

	ret = pinctrl_utils_reserve_map(pctldev, map, reserved_maps, num_maps,
					npins * (!!pmux + !!nconfigs));
	if (ret)
		goto out_free;

	for (i = 0; i < npins; i++) {
		const char *gname = pctl->group_names[pids[i]];

		if (pmux) {
			ret = pinctrl_utils_add_map_mux(pctldev, map,
							reserved_maps, num_maps,
							gname,
							pe2204_func_names[pmux[i]]);
			if (ret)
				goto out_free;
		}

		if (nconfigs) {
			ret = pinctrl_utils_add_map_configs(pctldev, map,
							    reserved_maps,
							    num_maps, gname,
							    configs, nconfigs,
							    PIN_MAP_TYPE_CONFIGS_PIN);
			if (ret)
				goto out_free;
		}
	}

out_free:
	kfree(configs);
	devm_kfree(pctl->dev, pids);
	devm_kfree(pctl->dev, pmux);
	return ret;
}

static int pe2204_dt_node_to_map(struct pinctrl_dev *pctldev,
				 struct device_node *np,
				 struct pinctrl_map **map,
				 unsigned int *num_maps)
{
	DECLARE_BITMAP(seen, PE2204_NPINS);
	unsigned int reserved_maps = 0;
	int ret;

	*map = NULL;
	*num_maps = 0;
	bitmap_zero(seen, PE2204_NPINS);

	if (of_property_present(np, "pinmux") ||
	    of_property_present(np, "pins")) {
		ret = pe2204_dt_subnode_to_map(pctldev, np, seen, map,
					       &reserved_maps, num_maps);
		if (ret)
			goto err_free;
		return 0;
	}

	if (!of_get_available_child_count(np))
		return -EINVAL;

	for_each_available_child_of_node_scoped(np, child) {
		ret = pe2204_dt_subnode_to_map(pctldev, child, seen, map,
					       &reserved_maps, num_maps);
		if (ret)
			goto err_free;
	}

	return 0;

err_free:
	pinctrl_utils_free_map(pctldev, *map, *num_maps);
	*map = NULL;
	*num_maps = 0;
	return ret;
}

static const struct pinctrl_ops pe2204_pctl_ops = {
	.get_groups_count = pe2204_get_groups_count,
	.get_group_name = pe2204_get_group_name,
	.get_group_pins = pe2204_get_group_pins,
	.pin_dbg_show = pe2204_pin_dbg_show,
	.dt_node_to_map = pe2204_dt_node_to_map,
	.dt_free_map = pinctrl_utils_free_map,
};

static int pe2204_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(pe2204_func_names);
}

static const char *pe2204_get_function_name(struct pinctrl_dev *pctldev,
					    unsigned int selector)
{
	return pe2204_func_names[selector];
}

static int pe2204_get_function_groups(struct pinctrl_dev *pctldev,
				      unsigned int selector,
				      const char *const **groups,
				      unsigned int *num_groups)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	*groups = pctl->group_names;
	*num_groups = PE2204_NPINS;
	return 0;
}

static int pe2204_set_mux(struct pinctrl_dev *pctldev,
			  unsigned int func_selector,
			  unsigned int group_selector)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);

	pe2204_rmw(pctl, PE2204_REG0_OFFSET(group_selector),
		   PE2204_REG0_FUNC_MASK,
		   FIELD_PREP(PE2204_REG0_FUNC_MASK, func_selector));
	return 0;
}

static int pe2204_gpio_request_enable(struct pinctrl_dev *pctldev,
				      struct pinctrl_gpio_range *range,
				      unsigned int offset)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	int func = pe2204_pin_gpio_func(offset);

	if (func < 0)
		return func;

	pe2204_rmw(pctl, PE2204_REG0_OFFSET(offset), PE2204_REG0_FUNC_MASK,
		   FIELD_PREP(PE2204_REG0_FUNC_MASK, func));
	return 0;
}

static const struct pinmux_ops pe2204_pmx_ops = {
	.get_functions_count = pe2204_get_functions_count,
	.get_function_name = pe2204_get_function_name,
	.get_function_groups = pe2204_get_function_groups,
	.set_mux = pe2204_set_mux,
	.gpio_request_enable = pe2204_gpio_request_enable,
	.strict = true,
};

static u32 pe2204_encode_delay(u32 ps, bool is_out)
{
	u32 best_diff = U32_MAX;
	u32 best_code = 0;
	u32 coarse, fine;

	if (!ps)
		return 0;

	for (coarse = 0; coarse < PE2204_DELAY_STEPS; coarse++) {
		for (fine = 0; fine < PE2204_DELAY_STEPS; fine++) {
			u32 cur = (coarse + 1) * PE2204_DELAY_COARSE_PS +
				  (fine + 1) * PE2204_DELAY_FINE_PS;
			u32 diff = abs_diff(cur, ps);

			if (diff < best_diff) {
				best_diff = diff;
				best_code = FIELD_PREP(PE2204_DELAY_COARSE_MASK, coarse) |
					    FIELD_PREP(PE2204_DELAY_FINE_MASK, fine);
			}
		}
	}

	if (is_out)
		return PE2204_REG1_OUT_EN |
		       FIELD_PREP(PE2204_REG1_OUT_DELAY_MASK, best_code);

	return PE2204_REG1_IN_EN |
	       FIELD_PREP(PE2204_REG1_IN_DELAY_MASK, best_code);
}

static u32 pe2204_decode_delay(u32 reg1, bool is_out)
{
	u32 code;

	if (is_out) {
		if (!(reg1 & PE2204_REG1_OUT_EN))
			return 0;
		code = FIELD_GET(PE2204_REG1_OUT_DELAY_MASK, reg1);
	} else {
		if (!(reg1 & PE2204_REG1_IN_EN))
			return 0;
		code = FIELD_GET(PE2204_REG1_IN_DELAY_MASK, reg1);
	}

	return (FIELD_GET(PE2204_DELAY_COARSE_MASK, code) + 1) *
	       PE2204_DELAY_COARSE_PS +
	       (FIELD_GET(PE2204_DELAY_FINE_MASK, code) + 1) *
	       PE2204_DELAY_FINE_PS;
}

static int pe2204_pinconf_get(struct pinctrl_dev *pctldev,
			      unsigned int pin, unsigned long *config)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	u32 param = pinconf_to_config_param(*config);
	u32 reg0, pull, arg = 0;

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		reg0 = readl(pctl->base + PE2204_REG0_OFFSET(pin));
		pull = FIELD_GET(PE2204_REG0_PULL_MASK, reg0);
		if (pull != PE2204_PULL_NONE)
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		reg0 = readl(pctl->base + PE2204_REG0_OFFSET(pin));
		pull = FIELD_GET(PE2204_REG0_PULL_MASK, reg0);
		if (pull != PE2204_PULL_DOWN)
			return -EINVAL;
		arg = 1;
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		reg0 = readl(pctl->base + PE2204_REG0_OFFSET(pin));
		pull = FIELD_GET(PE2204_REG0_PULL_MASK, reg0);
		if (pull != PE2204_PULL_UP)
			return -EINVAL;
		arg = 1;
		break;
	case PE2204_PIN_CFG_DRIVE_STRENGTH:
		reg0 = readl(pctl->base + PE2204_REG0_OFFSET(pin));
		arg = FIELD_GET(PE2204_REG0_DRIVE_MASK, reg0);
		break;
	case PIN_CONFIG_SKEW_DELAY_INPUT_PS:
		if (!pe2204_pin_has_reg1(pin))
			return -ENOTSUPP;
		arg = pe2204_decode_delay(readl(pctl->base +
						PE2204_REG1_OFFSET(pin)),
					  false);
		break;
	case PIN_CONFIG_SKEW_DELAY_OUTPUT_PS:
		if (!pe2204_pin_has_reg1(pin))
			return -ENOTSUPP;
		arg = pe2204_decode_delay(readl(pctl->base +
						PE2204_REG1_OFFSET(pin)),
					  true);
		break;
	default:
		return -ENOTSUPP;
	}

	*config = pinconf_to_config_packed(param, arg);
	return 0;
}

static int pe2204_pinconf_set(struct pinctrl_dev *pctldev, unsigned int pin,
			      unsigned long *configs, unsigned int num_configs)
{
	struct pe2204_pinctrl *pctl = pinctrl_dev_get_drvdata(pctldev);
	u32 reg0_mask = 0, reg0_val = 0;
	u32 reg1_mask = 0, reg1_val = 0;
	unsigned int i;

	for (i = 0; i < num_configs; i++) {
		u32 param = pinconf_to_config_param(configs[i]);
		u32 arg = pinconf_to_config_argument(configs[i]);

		switch (param) {
		case PIN_CONFIG_BIAS_DISABLE:
		case PIN_CONFIG_BIAS_PULL_DOWN:
		case PIN_CONFIG_BIAS_PULL_UP: {
			u32 pull = PE2204_PULL_NONE;

			if (param != PIN_CONFIG_BIAS_DISABLE) {
				if (arg > 1)
					return -EINVAL;
				if (arg)
					pull = param == PIN_CONFIG_BIAS_PULL_UP ?
					       PE2204_PULL_UP : PE2204_PULL_DOWN;
			}
			reg0_mask |= PE2204_REG0_PULL_MASK;
			reg0_val = (reg0_val & ~PE2204_REG0_PULL_MASK) |
				   FIELD_PREP(PE2204_REG0_PULL_MASK, pull);
			break;
		}
		case PE2204_PIN_CFG_DRIVE_STRENGTH:
			if (arg > FIELD_MAX(PE2204_REG0_DRIVE_MASK))
				return -EINVAL;
			reg0_mask |= PE2204_REG0_DRIVE_MASK;
			reg0_val = (reg0_val & ~PE2204_REG0_DRIVE_MASK) |
				   FIELD_PREP(PE2204_REG0_DRIVE_MASK, arg);
			break;
		case PIN_CONFIG_SKEW_DELAY_INPUT_PS:
			if (!pe2204_pin_has_reg1(pin) || arg > PE2204_DELAY_MAX_PS)
				return -EINVAL;
			reg1_mask |= PE2204_REG1_IN_MASK;
			reg1_val = (reg1_val & ~PE2204_REG1_IN_MASK) |
				   pe2204_encode_delay(arg, false);
			break;
		case PIN_CONFIG_SKEW_DELAY_OUTPUT_PS:
			if (!pe2204_pin_has_reg1(pin) || arg > PE2204_DELAY_MAX_PS)
				return -EINVAL;
			reg1_mask |= PE2204_REG1_OUT_MASK;
			reg1_val = (reg1_val & ~PE2204_REG1_OUT_MASK) |
				   pe2204_encode_delay(arg, true);
			break;
		default:
			return -ENOTSUPP;
		}
	}

	if (reg0_mask)
		pe2204_rmw(pctl, PE2204_REG0_OFFSET(pin), reg0_mask, reg0_val);
	if (reg1_mask)
		pe2204_rmw(pctl, PE2204_REG1_OFFSET(pin), reg1_mask, reg1_val);

	return 0;
}

static const struct pinconf_ops pe2204_pinconf_ops = {
	.is_generic = true,
	.pin_config_get = pe2204_pinconf_get,
	.pin_config_set = pe2204_pinconf_set,
};

static const struct pinconf_generic_params pe2204_custom_params[] = {
	{ "phytium,drive-strength", PE2204_PIN_CFG_DRIVE_STRENGTH, 0 },
};

#ifdef CONFIG_DEBUG_FS
static const struct pin_config_item pe2204_custom_conf_items[] = {
	PCONFDUMP(PE2204_PIN_CFG_DRIVE_STRENGTH, "drive strength", NULL, true),
};
#endif

static int pe2204_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pe2204_pinctrl *pctl;
	struct pinctrl_dev *pctldev;
	unsigned int pin;
	int ret;

	pctl = devm_kzalloc_obj(dev, *pctl);
	if (!pctl)
		return -ENOMEM;

	pctl->dev = dev;
	raw_spin_lock_init(&pctl->lock);

	pctl->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pctl->base))
		return PTR_ERR(pctl->base);

	for (pin = 0; pin < PE2204_NPINS; pin++) {
		scnprintf(pctl->pin_names[pin], sizeof(pctl->pin_names[pin]),
			  "pin%u", pin);
		pctl->pins[pin].number = pin;
		pctl->pins[pin].name = pctl->pin_names[pin];
		pctl->group_names[pin] = pctl->pin_names[pin];
	}

	pctl->desc.name = dev_name(dev);
	pctl->desc.pins = pctl->pins;
	pctl->desc.npins = PE2204_NPINS;
	pctl->desc.pctlops = &pe2204_pctl_ops;
	pctl->desc.pmxops = &pe2204_pmx_ops;
	pctl->desc.confops = &pe2204_pinconf_ops;
	pctl->desc.num_custom_params = ARRAY_SIZE(pe2204_custom_params);
	pctl->desc.custom_params = pe2204_custom_params;
#ifdef CONFIG_DEBUG_FS
	pctl->desc.custom_conf_items = pe2204_custom_conf_items;
#endif

	ret = devm_pinctrl_register_and_init(dev, &pctl->desc, pctl, &pctldev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register pinctrl device\n");

	return pinctrl_enable(pctldev);
}

static const struct of_device_id pe2204_pinctrl_of_match[] = {
	{ .compatible = "phytium,pe2204-pinctrl" },
	{ }
};

static struct platform_driver pe2204_pinctrl_driver = {
	.probe = pe2204_pinctrl_probe,
	.driver = {
		.name = "pe2204-pinctrl",
		.of_match_table = pe2204_pinctrl_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(pe2204_pinctrl_driver);

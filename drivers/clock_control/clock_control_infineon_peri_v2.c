/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Linumiz
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_peri_clk

#include <zephyr/drivers/clock_control/clock_control_ifx.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/devicetree.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <cy_sysclk.h>

#if defined(CONFIG_INFINEON_PSE84_PROTECTION)
#include <infineon_pse84_alias.h>
#endif

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(infineon_peri_v2, CONFIG_CLOCK_CONTROL_LOG_LEVEL);

#define IFX_PERI_INIT_PRIO     UTIL_INC(CONFIG_CLOCK_CONTROL_INIT_PRIORITY)

#define IFX_PERI_DIV_8         0U
#define IFX_PERI_DIV_16        1U
#define IFX_PERI_DIV_16_5      2U
#define IFX_PERI_DIV_24_5      3U

#define IFX_FRAC_STEPS         32U

/* A group with a reg property has its registers written here. One without
 * is reached through the vendor library.
 */
#define IFX_PERI_NATIVE DT_ANY_INST_HAS_PROP_STATUS_OKAY(reg)
#define IFX_PERI_HAL    (!DT_ALL_INST_HAS_PROP_STATUS_OKAY(reg))

/* Registers of a peripheral clock group */
#define IFX_PCLK_DIV_CMD               0x0U
#define IFX_PCLK_CLOCK_CTL(n)          (0xc00U + ((n) * 4U))
#define IFX_PCLK_DIV_CTL(type, n)      (0x1000U + ((type) * 0x400U) + ((n) * 4U))

#define IFX_PCLK_DIV_CMD_DIV_SEL       GENMASK(7, 0)
#define IFX_PCLK_DIV_CMD_TYPE_SEL      GENMASK(9, 8)
/* No divider to align the phase with */
#define IFX_PCLK_DIV_CMD_PA_NONE       (GENMASK(25, 24) | GENMASK(23, 16))
#define IFX_PCLK_DIV_CMD_DISABLE       BIT(30)
#define IFX_PCLK_DIV_CMD_ENABLE        BIT(31)

#define IFX_PCLK_CLOCK_CTL_DIV_SEL     GENMASK(7, 0)
#define IFX_PCLK_CLOCK_CTL_TYPE_SEL    GENMASK(9, 8)

#define IFX_PCLK_DIV_CTL_EN            BIT(0)
#define IFX_PCLK_DIV_CTL_FRAC          GENMASK(7, 3)
#define IFX_PCLK_DIV_CTL_INT_POS       8U

#define IFX_PCLK_PERI_NUM              GENMASK(7, 0)
#define IFX_PCLK_GROUP_INST            GENMASK(23, 8)
#define IFX_PCLK_INST                  GENMASK(23, 16)

struct ifx_peri_div_info {
	uint32_t clock_div;
	uint32_t div_ord;
	uint8_t div_type;
	uint8_t div_inst;
	uint8_t frac;
};

struct ifx_peri_config {
	const struct device *src_ctlr;
	const struct ifx_peri_div_info *dividers;
	/* The group's registers, or 0 when the vendor library reaches them */
	uintptr_t base;
	/* The rate of the source clock if devicetree gives it, or 0 */
	uint32_t src_freq;
	uint32_t peri_clk_inst;
	uint16_t num_dividers;
	uint8_t src_clk_id;
};

struct ifx_peri_data {
	uint32_t src_clk_freq;
	struct k_spinlock lock;
};

static inline bool div_is_frac(uint8_t type)
{
	return (type == IFX_PERI_DIV_16_5) || (type == IFX_PERI_DIV_24_5);
}

#if IFX_PERI_NATIVE
static uint32_t div_int_mask(uint8_t type)
{
	switch (type) {
	case IFX_PERI_DIV_8:
		return GENMASK(15, 8);
	case IFX_PERI_DIV_24_5:
		return GENMASK(31, 8);
	default:
		return GENMASK(23, 8);
	}
}

static inline uintptr_t ifx_peri_regs(const struct ifx_peri_config *cfg)
{
#if defined(CONFIG_INFINEON_PSE84_PROTECTION)
	/* The divider block of a PERI instance that is opened to the other
	 * image answers this one at its non-secure address.
	 */
	return ifx_pse84_pclk_addr(FIELD_GET(IFX_PCLK_INST, cfg->peri_clk_inst), cfg->base);
#else
	return cfg->base;
#endif
}
#endif

static void div_disable(const struct ifx_peri_config *cfg, uint8_t type, uint8_t inst)
{
#if IFX_PERI_NATIVE
	if (cfg->base != 0U) {
		sys_write32(IFX_PCLK_DIV_CMD_DISABLE | IFX_PCLK_DIV_CMD_PA_NONE |
			    FIELD_PREP(IFX_PCLK_DIV_CMD_TYPE_SEL, type) |
			    FIELD_PREP(IFX_PCLK_DIV_CMD_DIV_SEL, inst),
			    ifx_peri_regs(cfg) + IFX_PCLK_DIV_CMD);
		return;
	}
#endif
#if IFX_PERI_HAL
	Cy_SysClk_PeriPclkDisableDivider((en_clk_dst_t)cfg->peri_clk_inst,
					 (cy_en_divider_types_t)type, inst);
#endif
}

static int div_enable(const struct ifx_peri_config *cfg, uint8_t type, uint8_t inst)
{
#if IFX_PERI_NATIVE
	if (cfg->base != 0U) {
		uintptr_t cmd = ifx_peri_regs(cfg) + IFX_PCLK_DIV_CMD;

		sys_write32(IFX_PCLK_DIV_CMD_ENABLE | IFX_PCLK_DIV_CMD_PA_NONE |
			    FIELD_PREP(IFX_PCLK_DIV_CMD_TYPE_SEL, type) |
			    FIELD_PREP(IFX_PCLK_DIV_CMD_DIV_SEL, inst), cmd);
		/* The write is buffered: a read sees it through. */
		(void)sys_read32(cmd);
		return 0;
	}
#endif
#if IFX_PERI_HAL
	if (Cy_SysClk_PeriPclkEnableDivider((en_clk_dst_t)cfg->peri_clk_inst,
					    (cy_en_divider_types_t)type,
					    inst) != CY_SYSCLK_SUCCESS) {
		return -EIO;
	}
#endif
	return 0;
}

/* int_div is the divider less one, as the register holds it. */
static int div_set(const struct ifx_peri_config *cfg, uint8_t type, uint8_t inst,
		   uint32_t int_div, uint8_t frac)
{
#if IFX_PERI_NATIVE
	if (cfg->base != 0U) {
		uintptr_t ctl = ifx_peri_regs(cfg) + IFX_PCLK_DIV_CTL(type, inst);
		uint32_t mask = div_int_mask(type);
		uint32_t val = sys_read32(ctl);

		if ((int_div > (mask >> IFX_PCLK_DIV_CTL_INT_POS)) ||
		    (frac >= IFX_FRAC_STEPS)) {
			return -EINVAL;
		}

		val &= ~(mask | IFX_PCLK_DIV_CTL_FRAC);
		val |= int_div << IFX_PCLK_DIV_CTL_INT_POS;
		if (div_is_frac(type)) {
			val |= FIELD_PREP(IFX_PCLK_DIV_CTL_FRAC, frac);
		}
		sys_write32(val, ctl);
		return 0;
	}
#endif
#if IFX_PERI_HAL
	en_clk_dst_t clock_id = (en_clk_dst_t)cfg->peri_clk_inst;

	if (div_is_frac(type)) {
		if (Cy_SysClk_PeriPclkSetFracDivider(clock_id, (cy_en_divider_types_t)type,
						     inst, int_div, frac) != CY_SYSCLK_SUCCESS) {
			return -EIO;
		}
	} else {
		if (Cy_SysClk_PeriPclkSetDivider(clock_id, (cy_en_divider_types_t)type,
						 inst, int_div) != CY_SYSCLK_SUCCESS) {
			return -EIO;
		}
	}
#endif
	return 0;
}

#if IFX_PERI_NATIVE
static void div_get(const struct ifx_peri_config *cfg, uint8_t type, uint8_t inst,
		    uint32_t *int_div, uint32_t *frac)
{
	uint32_t val = sys_read32(ifx_peri_regs(cfg) + IFX_PCLK_DIV_CTL(type, inst));

	*int_div = (val & div_int_mask(type)) >> IFX_PCLK_DIV_CTL_INT_POS;
	*frac = div_is_frac(type) ? FIELD_GET(IFX_PCLK_DIV_CTL_FRAC, val) : 0U;
}

/* Whether a divider is enabled and holds the given value. */
static bool div_runs_at(const struct ifx_peri_config *cfg, uint8_t type, uint8_t inst,
			uint32_t int_div, uint32_t frac)
{
	uint32_t val = sys_read32(ifx_peri_regs(cfg) + IFX_PCLK_DIV_CTL(type, inst));
	uint32_t cur_int;
	uint32_t cur_frac;

	div_get(cfg, type, inst, &cur_int, &cur_frac);

	return ((val & IFX_PCLK_DIV_CTL_EN) != 0U) && (cur_int == int_div) &&
	       (cur_frac == (div_is_frac(type) ? frac : 0U));
}
#endif


/* Connects a peripheral, by its clock id, to a divider. */
static int div_assign(const struct ifx_peri_config *cfg, uint32_t clock_id, uint8_t type,
		      uint8_t inst)
{
#if IFX_PERI_NATIVE
	if (cfg->base != 0U) {
		sys_write32(FIELD_PREP(IFX_PCLK_CLOCK_CTL_TYPE_SEL, type) |
			    FIELD_PREP(IFX_PCLK_CLOCK_CTL_DIV_SEL, inst),
			    ifx_peri_regs(cfg) +
			    IFX_PCLK_CLOCK_CTL(FIELD_GET(IFX_PCLK_PERI_NUM, clock_id)));
		return 0;
	}
#endif
#if IFX_PERI_HAL
	if (Cy_SysClk_PeriPclkAssignDivider((en_clk_dst_t)(cfg->peri_clk_inst | clock_id),
					    (cy_en_divider_types_t)type,
					    inst) != CY_SYSCLK_SUCCESS) {
		return -EIO;
	}
#endif
	return 0;
}

/* The rate of the clock the group's dividers divide. */
static int src_rate(const struct device *dev, uint32_t *rate)
{
	const struct ifx_peri_config *cfg = dev->config;
	struct ifx_peri_data *data = dev->data;

	if (cfg->src_freq != 0U) {
		*rate = cfg->src_freq;
	} else if (cfg->base != 0U) {
		/* Asked each time: the root clocks may change. */
		*rate = Cy_SysClk_ClkHfGetFrequency(cfg->src_clk_id);
	} else {
		*rate = data->src_clk_freq;
	}

	return (*rate == 0U) ? -EIO : 0;
}

static int check_divider_range(uint32_t int_div, uint8_t type)
{
	uint32_t max;

	switch (type) {
	case IFX_PERI_DIV_8:
		max = (1U << 8);
		break;
	case IFX_PERI_DIV_16:
	case IFX_PERI_DIV_16_5:
		max = (1U << 16);
		break;
	case IFX_PERI_DIV_24_5:
		max = (1U << 24);
		break;
	default:
		return -EINVAL;
	}

	return ((int_div == 0U) || (int_div > max)) ? -ERANGE : 0;
}

static const struct ifx_peri_div_info *
find_divider(const struct ifx_peri_config *cfg, uint32_t div_ord)
{
	for (uint16_t i = 0U; i < cfg->num_dividers; i++) {
		const struct ifx_peri_div_info *d = &cfg->dividers[i];

		if (d->div_ord == div_ord) {
			return d;
		}
	}

	return NULL;
}

static int program_divider(const struct ifx_peri_config *cfg, uint8_t type, uint8_t inst,
			   uint32_t int_div, uint8_t frac)
{
	int ret;

	ret = check_divider_range(int_div, type);
	if (ret != 0) {
		return ret;
	}

	div_disable(cfg, type, inst);
	ret = div_set(cfg, type, inst, int_div - 1U, frac);
	if (ret != 0) {
		return ret;
	}

	return div_enable(cfg, type, inst);
}

static int ifx_peri_set_rate(const struct device *dev,
			     clock_control_subsys_t sys,
			     clock_control_subsys_rate_t rate)
{
	struct ifx_clk_peri *clk = (struct ifx_clk_peri *)sys;
	const struct ifx_peri_config *cfg = dev->config;
	struct ifx_peri_data *data = dev->data;
	const uint32_t *req = (const uint32_t *)rate;
	const struct ifx_peri_div_info *d;
	k_spinlock_key_t key;
	uint32_t src_freq;
	uint32_t int_div;
	uint8_t frac = 0U;
	int ret;

	if (clk == NULL) {
		return -EINVAL;
	}

	d = find_divider(cfg, clk->div_ord);
	if (d == NULL) {
		return -EINVAL;
	}

	ret = src_rate(dev, &src_freq);
	if (ret != 0) {
		return ret;
	}

	if ((req == NULL) || (*req == 0U) || (*req > src_freq)) {
		return -EINVAL;
	}

	int_div = src_freq / *req;
	if (div_is_frac(d->div_type)) {
		frac = (uint8_t)(((uint64_t)(src_freq - (int_div * *req)) *
				  IFX_FRAC_STEPS) / *req);
	}

	key = k_spin_lock(&data->lock);

	if (cfg->base != 0U) {
#if IFX_PERI_NATIVE
		/* A divider value in devicetree is what the divider starts
		 * with. A divider that already runs at the rate is left
		 * running, for the other peripherals it may feed.
		 */
		if (div_runs_at(cfg, d->div_type, d->div_inst, int_div - 1U, frac)) {
			ret = div_assign(cfg, clk->rootclk_id, d->div_type, d->div_inst);
			goto out;
		}
#endif
	} else if (d->clock_div != 0U) {
		/* divider already programmed at init: only connect the
		 * peripheral to it.
		 */
		if ((d->clock_div != int_div) || ((frac != 0) && (d->frac != frac))) {
			LOG_ERR("Use frequency-based clock configuration over fixed dividers.");
			ret = -ENOTSUP;
			goto out;
		}

		ret = div_assign(cfg, clk->rootclk_id, d->div_type, d->div_inst);
		goto out;
	}

	ret = program_divider(cfg, d->div_type, d->div_inst, int_div, frac);
	if (ret == 0) {
		ret = div_assign(cfg, clk->rootclk_id, d->div_type, d->div_inst);
	}

out:
	k_spin_unlock(&data->lock, key);

	return ret;
}

#if IFX_PERI_NATIVE
static int div_rate(const struct device *dev, uint8_t type, uint8_t inst, uint32_t *rate)
{
	const struct ifx_peri_config *cfg = dev->config;
	uint32_t src_freq;
	uint32_t int_div;
	uint32_t frac;
	int ret;

	ret = src_rate(dev, &src_freq);
	if (ret != 0) {
		return ret;
	}

	div_get(cfg, type, inst, &int_div, &frac);
	/* The divider is the integer plus one, and a number of 32nds. */
	*rate = (uint32_t)DIV_ROUND_CLOSEST((uint64_t)src_freq * IFX_FRAC_STEPS,
					    ((uint64_t)(int_div + 1U) * IFX_FRAC_STEPS) + frac);

	return 0;
}
#endif

static int ifx_peri_get_rate(const struct device *dev,
			     clock_control_subsys_t sys, uint32_t *rate)
{
	struct ifx_clk_peri *clk = (struct ifx_clk_peri *)sys;
	const struct ifx_peri_config *cfg = dev->config;
	struct ifx_peri_data *data = dev->data;
	const struct ifx_peri_div_info *d;

	if ((rate == NULL) || (clk == NULL)) {
		return -EINVAL;
	}

	d = find_divider(cfg, clk->div_ord);
	if (d == NULL) {
		return -EINVAL;
	}

#if IFX_PERI_NATIVE
	if (cfg->base != 0U) {
		return div_rate(dev, d->div_type, d->div_inst, rate);
	}
#endif
#if IFX_PERI_HAL
	K_SPINLOCK(&data->lock) {
		*rate = Cy_SysClk_PeriPclkGetFrequency((en_clk_dst_t)cfg->peri_clk_inst,
					       (cy_en_divider_types_t)d->div_type,
					       d->div_inst);
	}
#else
	ARG_UNUSED(data);
#endif

	return 0;
}

/* Connects a peripheral to its divider, which devicetree or another user of
 * the divider has set.
 */
static int ifx_peri_on(const struct device *dev, clock_control_subsys_t sys)
{
	struct ifx_clk_peri *clk = (struct ifx_clk_peri *)sys;
	const struct ifx_peri_config *cfg = dev->config;
	struct ifx_peri_data *data = dev->data;
	const struct ifx_peri_div_info *d;
	int ret;

	if (clk == NULL) {
		return -EINVAL;
	}

	d = find_divider(cfg, clk->div_ord);
	if (d == NULL) {
		return -EINVAL;
	}

	K_SPINLOCK(&data->lock) {
		ret = div_assign(cfg, clk->rootclk_id, d->div_type, d->div_inst);
	}

	return ret;
}

static int ifx_peri_init(const struct device *dev)
{
	const struct ifx_peri_config *cfg = dev->config;
	struct ifx_peri_data *data = dev->data;
	int ret;

	/* A group with its own register access asks for the rate of its
	 * source when it is needed, so one that no peripheral uses asks
	 * nothing.
	 */
	if (cfg->src_ctlr != NULL) {
		struct ifx_clk src = {
			.clk = IFX_CLK_HF,
			.clk_id = cfg->src_clk_id,
		};

		ret = clock_control_get_rate(cfg->src_ctlr, (clock_control_subsys_t)&src,
					     &data->src_clk_freq);
		if ((ret != 0) || (data->src_clk_freq == 0U)) {
			LOG_ERR("source CLK_HF%u rate unavailable (ret=%d)", cfg->src_clk_id,
				ret);
			return (ret != 0) ? ret : -EINVAL;
		}
	}

	/* Program the dividers that has a divider value. Dividers without
	 * a value are left for the peripheral to configure via set_rate().
	 */
	for (uint16_t i = 0U; i < cfg->num_dividers; i++) {
		const struct ifx_peri_div_info *d = &cfg->dividers[i];

		if (d->clock_div == 0U) {
			continue;
		}

		ret = program_divider(cfg, d->div_type, d->div_inst, d->clock_div, d->frac);
		if (ret != 0) {
			LOG_ERR("preset divider type=%u inst=%u div=%u failed (%d)",
				d->div_type, d->div_inst, d->clock_div, ret);
			return ret;
		}
	}

	return 0;
}

static DEVICE_API(clock_control, ifx_peri_api) = {
	.on = ifx_peri_on,
	.get_rate = ifx_peri_get_rate,
	.set_rate = ifx_peri_set_rate,
};

#define IFX_PERI_DIV_ENTRY(child)						\
	{									\
		.div_ord = DT_DEP_ORD(child),					\
		.div_type = DT_PROP(child, div_type),				\
		.div_inst = DT_PROP(child, channel),				\
		.clock_div = DT_PROP_OR(child, clock_div, 0),			\
		.frac = DT_PROP_OR(child, div_frac_value, 0),			\
	},

#define IFX_PERI_INIT(inst)							\
	static const struct ifx_peri_div_info dividers_##inst[] = {		\
		DT_INST_FOREACH_CHILD_STATUS_OKAY(inst, IFX_PERI_DIV_ENTRY) {0},\
	};									\
										\
	static const struct ifx_peri_config cfg_##inst = {			\
		COND_CODE_1(DT_INST_NODE_HAS_PROP(inst, reg),			\
			(.base = DT_INST_REG_ADDR(inst),			\
			 .src_clk_id = DT_PROP(DT_INST_PHANDLE(inst, clocks),	\
					       instance),),			\
			(.src_ctlr = DEVICE_DT_GET(DT_NODELABEL(clocks)),	\
			 .src_clk_id = DT_REG_ADDR(DT_INST_PHANDLE(inst,	\
								  clocks)),))	\
		.src_freq = DT_INST_PROP_OR(inst, clock_frequency, 0),		\
		.peri_clk_inst = DT_INST_PROP(inst, ifx_peri_clk_inst),		\
		.dividers = dividers_##inst,					\
		.num_dividers = ARRAY_SIZE(dividers_##inst),			\
	};									\
										\
	static struct ifx_peri_data data_##inst;				\
										\
	DEVICE_DT_INST_DEFINE(inst, ifx_peri_init, NULL, &data_##inst,		\
			      &cfg_##inst, PRE_KERNEL_1, IFX_PERI_INIT_PRIO,	\
			      &ifx_peri_api);

DT_INST_FOREACH_STATUS_OKAY(IFX_PERI_INIT)

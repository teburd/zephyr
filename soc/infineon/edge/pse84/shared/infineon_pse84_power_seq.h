/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef INFINEON_PSE84_POWER_SEQ_H_
#define INFINEON_PSE84_POWER_SEQ_H_

/* The register sequences that turn a power domain on and off and that start
 * and stop the CM55. They are run by whoever holds the registers: the Zephyr
 * drivers in a secure image, TF-M's power service otherwise. Nothing here
 * depends on either.
 *
 * Define IFX_SEQ_DELAY_US(us) before including this file.
 */

#include <stdbool.h>
#include <stdint.h>

#define IFX_SEQ_REG(addr) (*(volatile uint32_t *)(uintptr_t)(addr))

/* True when the condition holds, checked every step_us for up to timeout_us. */
#define IFX_SEQ_WAIT(cond, timeout_us, step_us)                                                    \
	({                                                                                         \
		uint32_t seq_waited_ = 0U;                                                         \
		while (!(cond) && (seq_waited_ < (timeout_us))) {                                  \
			IFX_SEQ_DELAY_US(step_us);                                                 \
			seq_waited_ += (step_us);                                                  \
		}                                                                                  \
		(cond);                                                                            \
	})

enum ifx_seq_result {
	IFX_SEQ_OK = 0,
	/* The power policy unit did not take the policy. */
	IFX_SEQ_POLICY,
	/* The domain did not come on. */
	IFX_SEQ_NOT_ON,
	/* Off is requested, and something in the domain still keeps it on. */
	IFX_SEQ_STILL_ON,
	/* The CM55 did not leave reset. */
	IFX_SEQ_NO_BOOT,
};

/*
 * Power domains
 */

/* Arm PPU registers */
#define IFX_PPU_PWPR 0x000U
#define IFX_PPU_PWSR 0x008U
#define IFX_PPU_DISR 0x010U

#define IFX_PPU_PWPR_DYNAMIC_EN 0x00000100U
/* Operating mode policy 1, dynamic: the reset value of these fields */
#define IFX_PPU_PWPR_OP_DEFAULT 0x01010000U
#define IFX_PPU_PWSR_STATUS     0x0000000fU
#define IFX_PPU_PWSR_DYN_STATUS 0x00000100U

#define IFX_PPU_STATUS_OFF 0U
#define IFX_PPU_STATUS_ON  8U

/* Power mode block: one dependency sense register per power domain */
#define IFX_PWRMODE_PD_SENSE(id) ((id) * 0x10U)
#define IFX_PWRMODE_CLK_SELECT   0x2000U

#define IFX_PPU_TIMEOUT_US 100000U
#define IFX_PPU_POLL_US    10U

struct ifx_ppu_seq {
	uintptr_t base;
	uintptr_t pwrmode;
	/* <host dest> pairs of the dependency matrix */
	const uint32_t *sense;
	const uint32_t *clear;
	uint32_t clk_select;
	uint32_t power_up_delay_us;
	uint8_t sense_len;
	uint8_t clear_len;
	uint8_t on_policy;
	bool policy_after_on;
	bool has_clk_select;
	bool wait_off;
};

static inline uint32_t ifx_ppu_seq_status(const struct ifx_ppu_seq *cfg)
{
	return IFX_SEQ_REG(cfg->base + IFX_PPU_PWSR) & IFX_PPU_PWSR_STATUS;
}

/* Let the PPU move between the given mode and ON by itself. */
static inline bool ifx_ppu_seq_policy(const struct ifx_ppu_seq *cfg, uint32_t mode)
{
	/* The whole register is written: its other fields survive a soft reset
	 * and a core reset through the CM55 control block needs dynamic
	 * transitions enabled.
	 */
	IFX_SEQ_REG(cfg->base + IFX_PPU_PWPR) =
		IFX_PPU_PWPR_OP_DEFAULT | IFX_PPU_PWPR_DYNAMIC_EN | mode;

	return IFX_SEQ_WAIT((IFX_SEQ_REG(cfg->base + IFX_PPU_PWSR) & IFX_PPU_PWSR_DYN_STATUS) != 0U,
			    IFX_PPU_TIMEOUT_US, IFX_PPU_POLL_US);
}

static inline void ifx_ppu_seq_dependencies(const struct ifx_ppu_seq *cfg, const uint32_t *pairs,
					    uint8_t len, bool set)
{
	for (uint8_t i = 0U; (i + 1U) < len; i += 2U) {
		uintptr_t reg = cfg->pwrmode + IFX_PWRMODE_PD_SENSE(pairs[i]);
		uint32_t bit = 1UL << pairs[i + 1U];

		if (set) {
			IFX_SEQ_REG(reg) |= bit;
		} else {
			IFX_SEQ_REG(reg) &= ~bit;
		}
	}
}

static inline enum ifx_seq_result ifx_ppu_seq_on(const struct ifx_ppu_seq *cfg)
{
	if (cfg->has_clk_select) {
		IFX_SEQ_REG(cfg->pwrmode + IFX_PWRMODE_CLK_SELECT) = cfg->clk_select;
	}

	/* Registers of a domain powered through its parent are not readable
	 * straight away.
	 */
	if (cfg->power_up_delay_us != 0U) {
		IFX_SEQ_DELAY_US(cfg->power_up_delay_us);
	}

	if (!cfg->policy_after_on && !ifx_ppu_seq_policy(cfg, cfg->on_policy)) {
		return IFX_SEQ_POLICY;
	}

	ifx_ppu_seq_dependencies(cfg, cfg->clear, cfg->clear_len, false);
	ifx_ppu_seq_dependencies(cfg, cfg->sense, cfg->sense_len, true);

	if (!IFX_SEQ_WAIT(ifx_ppu_seq_status(cfg) == IFX_PPU_STATUS_ON, IFX_PPU_TIMEOUT_US,
			  IFX_PPU_POLL_US)) {
		return IFX_SEQ_NOT_ON;
	}

	if (cfg->policy_after_on && !ifx_ppu_seq_policy(cfg, cfg->on_policy)) {
		return IFX_SEQ_POLICY;
	}

	return IFX_SEQ_OK;
}

static inline enum ifx_seq_result ifx_ppu_seq_off(const struct ifx_ppu_seq *cfg)
{
	if (!ifx_ppu_seq_policy(cfg, IFX_PPU_STATUS_OFF)) {
		return IFX_SEQ_POLICY;
	}

	ifx_ppu_seq_dependencies(cfg, cfg->sense, cfg->sense_len, false);

	/* The PPU powers the domain down by itself once nothing in it is
	 * active, so not being off yet is not a failure of the request.
	 */
	if (cfg->wait_off &&
	    !IFX_SEQ_WAIT(ifx_ppu_seq_status(cfg) == IFX_PPU_STATUS_OFF, IFX_PPU_TIMEOUT_US,
			  IFX_PPU_POLL_US)) {
		return IFX_SEQ_STILL_ON;
	}

	return IFX_SEQ_OK;
}

/* A domain's sequence from its infineon,pse84-ppu devicetree node. alias is
 * ORed into the addresses: the secure image reads the devicetree of the
 * non-secure image and uses the secure alias. sense and clear are arrays of
 * the node's dependency pairs, or NULL.
 */
#define IFX_PPU_SEQ_DT_INIT(node, alias, sense_pairs, clear_pairs)                                 \
	{                                                                                          \
		.base = DT_REG_ADDR(node) | (alias),                                               \
		.pwrmode = DT_REG_ADDR_BY_NAME(DT_PHANDLE(node, infineon_pwrmode), pdcm) |       \
			   (alias),                                                        \
		.sense = sense_pairs,                                                              \
		.sense_len = DT_PROP_LEN_OR(node, infineon_pdcm_sense, 0),                         \
		.clear = clear_pairs,                                                              \
		.clear_len = DT_PROP_LEN_OR(node, infineon_pdcm_clear, 0),                         \
		.clk_select = DT_PROP_OR(node, infineon_clk_select, 0),                            \
		.has_clk_select = DT_NODE_HAS_PROP(node, infineon_clk_select),                     \
		.power_up_delay_us = DT_PROP(node, infineon_power_up_delay_us),                    \
		.on_policy = DT_PROP(node, infineon_on_policy),                                    \
		.policy_after_on = DT_PROP(node, infineon_policy_after_on),                        \
		.wait_off = DT_PROP(node, infineon_wait_off),                                      \
	}

/*
 * CM55
 */

/* CM55 control block */
#define IFX_CM55_CTL                  0x0000U
#define IFX_CM55_CMD                  0x0004U
#define IFX_CM55_STATUS               0x0008U
#define IFX_CM55_EVENT_CTL            0x00C0U
#define IFX_CM55_NS_VECTOR_TABLE_BASE 0x1004U

#define IFX_CM55_CTL_CPU_WAIT      0x00000010U
#define IFX_CM55_CMD_RESET         0x00000001U
#define IFX_CM55_CMD_KEY           0x05FA0000U
#define IFX_CM55_CMD_KEY_MASK      0xFFFF0000U
#define IFX_CM55_STATUS_SLEEPING   0x00000001U
#define IFX_CM55_STATUS_SLEEPDEEP  0x00000002U
#define IFX_CM55_STATUS_SLEEP_MASK (IFX_CM55_STATUS_SLEEPING | IFX_CM55_STATUS_SLEEPDEEP)

/* Events the CM33 may send to the CM55 */
#define IFX_CM55_EVENT_FROM_CM33 0xFU

#define IFX_CM55_RESET_TIMEOUT_US 1000U

/* The park stub goes behind the control block, in the same memory. */
#define IFX_CM55_STUB_OFFSET 0x100U

static inline uint32_t ifx_cm55_seq_sleep_state(uintptr_t ctl)
{
	return IFX_SEQ_REG(ctl + IFX_CM55_STATUS) & IFX_CM55_STATUS_SLEEP_MASK;
}

static inline void ifx_cm55_seq_reset(uintptr_t ctl)
{
	uint32_t cmd = IFX_SEQ_REG(ctl + IFX_CM55_CMD) &
		       ~(IFX_CM55_CMD_RESET | IFX_CM55_CMD_KEY_MASK);

	IFX_SEQ_REG(ctl + IFX_CM55_CMD) = cmd | IFX_CM55_CMD_KEY | IFX_CM55_CMD_RESET;
}

/* Holds the core where it is. A core in deep sleep stays there. */
static inline void ifx_cm55_seq_hold(uintptr_t ctl)
{
	IFX_SEQ_REG(ctl + IFX_CM55_CTL) |= IFX_CM55_CTL_CPU_WAIT;
}

/* Holds the core and resets it: it executes nothing after this. */
static inline void ifx_cm55_seq_reset_hold(uintptr_t ctl)
{
	ifx_cm55_seq_hold(ctl);
	ifx_cm55_seq_reset(ctl);
	(void)IFX_SEQ_WAIT((IFX_SEQ_REG(ctl + IFX_CM55_CMD) & IFX_CM55_CMD_RESET) == 0U,
			   IFX_CM55_RESET_TIMEOUT_US, 1U);
}

/* Resets the core and lets it run from the given vector table. Call with
 * interrupts locked.
 */
static inline enum ifx_seq_result ifx_cm55_seq_boot(uintptr_t ctl, uint32_t vector_table)
{
	bool running;

	/* A core that is already executing is held and reset first. */
	if (ifx_cm55_seq_sleep_state(ctl) == 0U) {
		ifx_cm55_seq_reset_hold(ctl);
	}

	IFX_SEQ_REG(ctl + IFX_CM55_NS_VECTOR_TABLE_BASE) = vector_table;

	ifx_cm55_seq_reset(ctl);
	running = IFX_SEQ_WAIT(ifx_cm55_seq_sleep_state(ctl) == 0U, IFX_CM55_RESET_TIMEOUT_US, 1U);

	IFX_SEQ_REG(ctl + IFX_CM55_CTL) &= ~IFX_CM55_CTL_CPU_WAIT;
	IFX_SEQ_REG(ctl + IFX_CM55_EVENT_CTL) = IFX_CM55_EVENT_FROM_CM33;

	return running ? IFX_SEQ_OK : IFX_SEQ_NO_BOOT;
}

#endif /* INFINEON_PSE84_POWER_SEQ_H_ */

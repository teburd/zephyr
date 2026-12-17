/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * CM55 side of the stop handshake with the CM33 that owns power.
 */

#define DT_DRV_COMPAT infineon_pse84_cm55_agent

#include <zephyr/cache.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/mbox.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <cmsis_core.h>
#include <infineon_pse84_cm55.h>

LOG_MODULE_REGISTER(ifx_cm55_agent, LOG_LEVEL_INF);

#define CONTROL_NODE DT_INST_PHANDLE(0, infineon_control_region)

/* How often to look for a stop the owner asks for. There is no interrupt
 * from the owner for it.
 */
#define AGENT_POLL       K_MSEC(100)
#define AGENT_GRANT_WAIT K_MSEC(2000)

/* Cortex-M55 registers the park sequence needs */
#define EWIC_CR   (*(volatile uint32_t *)0xE0047000UL)
#define EWIC_ASCR (*(volatile uint32_t *)0xE0047004UL)
#define MSCR      (*(volatile uint32_t *)0xE001E000UL)
#define CPPWR     (*(volatile uint32_t *)0xE000E00CUL)

#define EWIC_CR_EN     BIT(0)
#define EWIC_ASCR_ASPU BIT(1)
#define MSCR_DCACTIVE  BIT(12)
#define MSCR_ICACTIVE  BIT(13)
#define CP10_CP11      (0xFUL << 20)

static struct ifx_cm55_control *const control =
	(struct ifx_cm55_control *)DT_REG_ADDR(CONTROL_NODE);
static const struct mbox_dt_spec request_tx = MBOX_DT_SPEC_INST_GET(0, request);

static ifx_cm55_quiesce_cb_t quiesce_cb;
static uint32_t boot;

/* The control block is in cached memory and the other writer is another
 * core. Only the owner's line is ever discarded and only this core's line
 * is ever written back.
 */
static uint32_t owner_word(void)
{
	(void)sys_cache_data_invd_range(control, IFX_CM55_CONTROL_LINE);

	return control->owner;
}

static void core_word_set(uint32_t state)
{
	control->core = IFX_CM55_WORD(boot, state);
	(void)sys_cache_data_flush_range(&control->core, IFX_CM55_CONTROL_LINE);
}

/* The owner wants this core to stop, whether or not it asked. */
static bool stop_agreed(void)
{
	uint32_t owner = owner_word();

	return (owner == IFX_CM55_WORD(boot, IFX_CM55_OWNER_GRANTED)) ||
	       (owner == IFX_CM55_WORD(boot, IFX_CM55_OWNER_STOP));
}

/* The core only stops asking for power when it is in deep sleep with
 * nothing able to wake it, the wake-up controller in charge, and nothing
 * left that needs retaining: caches off, floating point state given up.
 */
static FUNC_NORETURN void park(void)
{
	if (quiesce_cb != NULL) {
		quiesce_cb();
	}

	__disable_irq();

	/* Nothing enabled and nothing left pending: a pending interrupt
	 * would end every wait for interrupt at once.
	 */
	SysTick->CTRL = 0U;
	SCB->ICSR = SCB_ICSR_PENDSTCLR_Msk;
	for (size_t i = 0; i < ARRAY_SIZE(NVIC->ICER); i++) {
		NVIC->ICER[i] = 0xFFFFFFFFU;
		NVIC->ICPR[i] = 0xFFFFFFFFU;
	}

	/* From here on nothing runs but this function. */
	core_word_set(IFX_CM55_CORE_PARKED);

	EWIC_CR |= EWIC_CR_EN;
	EWIC_ASCR &= ~EWIC_ASCR_ASPU;

	SCB_DisableDCache();
	SCB_DisableICache();
	MSCR &= ~(MSCR_DCACTIVE | MSCR_ICACTIVE);

	__set_CONTROL(__get_CONTROL() & ~CONTROL_FPCA_Msk);
	FPU->FPCCR &= ~FPU_FPCCR_LSPACT_Msk;
	SCB->CPACR &= ~CP10_CP11;
	CPPWR |= CP10_CP11;
	__DSB();
	__ISB();

	PWRMODCTL->CPDLPSTATE = PWRMODCTL_CPDLPSTATE_CLPSTATE_Msk |
				PWRMODCTL_CPDLPSTATE_ELPSTATE_Msk |
				PWRMODCTL_CPDLPSTATE_RLPSTATE_Msk;

	SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;

	for (;;) {
		__DSB();
		__WFI();
	}
}

void ifx_cm55_agent_set_quiesce_cb(ifx_cm55_quiesce_cb_t cb)
{
	quiesce_cb = cb;
}

uint32_t ifx_cm55_agent_boot_count(void)
{
	return boot;
}

int ifx_cm55_agent_request_stop(void)
{
	k_timepoint_t end = sys_timepoint_calc(AGENT_GRANT_WAIT);

	core_word_set(IFX_CM55_CORE_REQUEST);
	(void)mbox_send_dt(&request_tx, NULL);

	while (!sys_timepoint_expired(end)) {
		if (stop_agreed()) {
			park();
		}
		k_sleep(K_MSEC(1));
	}

	/* The request stays withdrawn from here on, but the owner may have
	 * seen it already: the poll still honours a late grant.
	 */
	core_word_set(0U);

	return -ETIMEDOUT;
}

static void agent_poll(struct k_work *work);
static K_WORK_DELAYABLE_DEFINE(agent_work, agent_poll);

static void agent_poll(struct k_work *work)
{
	ARG_UNUSED(work);

	if (stop_agreed()) {
		LOG_INF("the owner asks this core to stop");
		park();
	}

	(void)k_work_schedule(&agent_work, AGENT_POLL);
}

static int agent_init(void)
{
	(void)sys_cache_data_invd_range(control, IFX_CM55_CONTROL_LINE);
	boot = control->boot;
	core_word_set(0U);

	(void)k_work_schedule(&agent_work, AGENT_POLL);

	return 0;
}

SYS_INIT(agent_init, APPLICATION, 0);

/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef SOC_INFINEON_PSE84_CM55_H_
#define SOC_INFINEON_PSE84_CM55_H_

#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/toolchain.h>

/**
 * Control block shared by the CM33 that owns power and the CM55 it starts
 * and stops. It lives in memory that stays powered while the CM55 is off.
 * Each word has one writer, and each writer has a cache line of its own:
 * the CM55 caches this memory, and writing a line back must not undo what
 * the other side wrote in the meantime.
 *
 * Every value carries the boot count of the CM55 instance it is about, so
 * that nothing left over from an earlier instance is acted on.
 */
#define IFX_CM55_CONTROL_LINE 32U

struct ifx_cm55_control {
	/** CM33: counts CM55 starts. Written before the core is released. */
	uint32_t boot;
	/** CM33: IFX_CM55_OWNER_* for this boot. */
	uint32_t owner;
	uint32_t reserved0[6];
	/** CM55: IFX_CM55_CORE_* for this boot. */
	uint32_t core;
	uint32_t reserved1[7];
};

BUILD_ASSERT(offsetof(struct ifx_cm55_control, core) == IFX_CM55_CONTROL_LINE);
BUILD_ASSERT(sizeof(struct ifx_cm55_control) == 2U * IFX_CM55_CONTROL_LINE);

#define IFX_CM55_WORD(boot, state) (((uint32_t)(boot) << 8) | (state))

/** The owner wants the CM55 to stop; it has not asked. */
#define IFX_CM55_OWNER_STOP    1U
/** The owner agrees to a stop the CM55 asked for. */
#define IFX_CM55_OWNER_GRANTED 2U

/** The CM55 asks to be stopped. */
#define IFX_CM55_CORE_REQUEST 1U
/** The CM55 has parked: nothing can wake it and it will not run again. */
#define IFX_CM55_CORE_PARKED  2U

/* CM33 side: the CM55 is a device of the image that owns it, started and
 * stopped with the calls of infineon_core.h.
 */

/* CM55 side */

/**
 * Called on the CM55 once a stop is agreed and before the core parks, to
 * finish what must not be cut off. It must return within a few hundred
 * milliseconds.
 */
typedef void (*ifx_cm55_quiesce_cb_t)(void);

/** Sets the function called before the core parks. */
void ifx_cm55_agent_set_quiesce_cb(ifx_cm55_quiesce_cb_t cb);

/**
 * Asks the owner to stop this core and parks it once the owner agrees.
 * Returns only when the owner did not agree in time.
 *
 * @retval -ETIMEDOUT the owner did not answer; the core keeps running.
 */
int ifx_cm55_agent_request_stop(void);

/** Boot count of this CM55 instance. */
uint32_t ifx_cm55_agent_boot_count(void);

#endif /* SOC_INFINEON_PSE84_CM55_H_ */

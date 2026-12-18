/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT infineon_pse84_protection

#include <zephyr/device.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/pm/device.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

#include <zephyr/dt-bindings/misc/infineon-pse84-ppc.h>
#include <zephyr/dt-bindings/misc/infineon-pse84-protection.h>

#include "infineon_pse84_alias.h"

#include <ifx_se_platform.h>

LOG_MODULE_REGISTER(ifx_protection, LOG_LEVEL_INF);

/* Memory protection controller */
#define MPC_CFG         0x000U
#define MPC_ROT_CTRL    0x200U
#define MPC_ROT_BLK_CFG 0x20CU
#define MPC_ROT_BLK_IDX 0x210U
#define MPC_ROT_BLK_PC  0x214U
#define MPC_ROT_BLK_LUT 0x218U

#define MPC_CFG_RESPONSE             BIT(4) /* bus error on a violation */
#define MPC_ROT_CTRL_AUTO_INC        BIT(8)
#define MPC_ROT_BLK_CFG_BLOCK_SIZE   GENMASK(3, 0)
#define MPC_ROT_BLK_CFG_INIT_ONGOING BIT(31)

/* One (W,R,NS) field of four bits per block, eight blocks per index */
#define MPC_BLOCKS_PER_IDX 8U
#define MPC_BLOCK_BITS     4U

#define MPC_ATTR_MASK      0x7U

#define MPC_INIT_TIMEOUT_US 10000U

/* Peripheral protection controller: one context mask per region, and one
 * bit per region in each attribute register array.
 */
#define PPC_PC_MASK(region) (0x1000U + ((region) * 4U))
#define PPC_NS_ATT(region)  (0x2000U + (((region) / 32U) * 4U))
#define PPC_S_P_ATT(region) (0x2400U + (((region) / 32U) * 4U))
#define PPC_NS_P_ATT(region) (0x4000U + (((region) / 32U) * 4U))

/* Contexts boot code keeps for itself. Context 0 does not read back the
 * same on every region, so it is left out when a write is checked.
 */
#define PPC_PC_BOOT   (BIT(0) | BIT(1))
#define PPC_PC_CHECK  GENMASK(7, 1)

/* Protection context of each role */
static const uint8_t role_pc[] = DT_INST_PROP(0, infineon_role_contexts);

BUILD_ASSERT(ARRAY_SIZE(role_pc) == IFX_ROLE_COUNT, "infineon,role-contexts: one per role");

#define ROLE_PC_CHECK(i, _)                                                                        \
	BUILD_ASSERT(DT_INST_PROP_BY_IDX(0, infineon_role_contexts, i) < 8,                        \
		     "infineon,role-contexts: protection contexts are 0 to 7")
LISTIFY(6, ROLE_PC_CHECK, (;));

/* A controller in a power domain loses its settings with that domain. */
#define CTRL_IN_DOMAIN(ctrl) DT_NODE_HAS_PROP(ctrl, power_domains)

/* Roles that only get what an entry gives them */
#if DT_INST_NODE_HAS_PROP(0, infineon_deny_by_default)
static const uint8_t deny_roles[] = DT_INST_PROP(0, infineon_deny_by_default);
#else
static const uint8_t deny_roles[0];
#endif

/*
 * Memory protection controllers
 */

struct mpc_ctrl {
	uintptr_t base;
	uint32_t block_size;
	/* The blocks that can be set */
	uint32_t first;
	uint32_t blocks;
	bool in_domain;
	/* Set by a request to the secure enclave, not through registers */
	bool enclave;
};

#define MPC_CTRL(node)                                                                             \
	{                                                                                          \
		.base = DT_REG_ADDR(node),                                                         \
		.block_size = DT_PROP(node, infineon_block_size),                                  \
		.first = DT_PROP_OR(node, infineon_first_offset, 0) /                              \
			 DT_PROP(node, infineon_block_size),                                       \
		.blocks = (DT_PROP(node, infineon_memory_size) -                                   \
			   DT_PROP_OR(node, infineon_first_offset, 0)) /                           \
			  DT_PROP(node, infineon_block_size),                                      \
		.in_domain = CTRL_IN_DOMAIN(node),                                                 \
		.enclave = DT_PROP(node, infineon_secure_enclave),                                 \
	},

#define MPC_CTRL_CHECK(node)                                                                       \
	BUILD_ASSERT(!DT_PROP(node, infineon_secure_enclave) ||                                    \
			     DT_PROP(node, infineon_block_size) == 0x1000,                         \
		     "protection: the secure enclave protects blocks of 4 kB");

DT_FOREACH_STATUS_OKAY(infineon_pse84_mpc, MPC_CTRL_CHECK)

static const struct mpc_ctrl mpc_ctrls[] = {DT_FOREACH_STATUS_OKAY(infineon_pse84_mpc, MPC_CTRL)};

/*
 * Memory entries
 */

struct mem_entry {
	const uintptr_t *mpcs;
	const uint8_t *access; /* <role access> pairs */
	uint32_t block_size;
	uint32_t first;
	uint32_t count;
	uint8_t num_mpcs;
	uint8_t access_len;
	bool in_domain;
	bool enclave;
};

#define MEM_GROUP          DT_INST_CHILD(0, memory)
#define MEM_CTRL(e)        DT_PHANDLE_BY_IDX(e, infineon_controllers, 0)
#define MEM_BLOCK(e)       DT_PROP(MEM_CTRL(e), infineon_block_size)
#define MEM_OFFSET(e)                                                                              \
	(DT_REG_ADDR(DT_PHANDLE(e, infineon_region)) & DT_PROP(MEM_CTRL(e), infineon_address_mask))
#define MEM_SIZE(e)        DT_REG_SIZE(DT_PHANDLE(e, infineon_region))
#define MEM_MPC_ADDR(e, prop, idx) DT_REG_ADDR(DT_PHANDLE_BY_IDX(e, prop, idx))

#define MEM_DEFINE(e)                                                                              \
	BUILD_ASSERT((MEM_OFFSET(e) % MEM_BLOCK(e)) == 0 && (MEM_SIZE(e) % MEM_BLOCK(e)) == 0,     \
		     "protection: " DT_NODE_PATH(e) " is not whole blocks of its memory");         \
	BUILD_ASSERT(MEM_OFFSET(e) + MEM_SIZE(e) <= DT_PROP(MEM_CTRL(e), infineon_memory_size),    \
		     "protection: " DT_NODE_PATH(e) " does not fit in its memory");                \
	BUILD_ASSERT((DT_PROP_LEN(e, infineon_access) % 2) == 0,                                   \
		     "protection: " DT_NODE_PATH(e) " needs <role access> pairs");                 \
	static const uintptr_t _CONCAT(mpcs_, e)[] = {                                             \
		DT_FOREACH_PROP_ELEM_SEP(e, infineon_controllers, MEM_MPC_ADDR, (,))};             \
	static const uint8_t _CONCAT(access_, e)[] = DT_PROP(e, infineon_access);

#define MEM_ENTRY(e)                                                                               \
	{                                                                                          \
		.mpcs = _CONCAT(mpcs_, e),                                                         \
		.num_mpcs = ARRAY_SIZE(_CONCAT(mpcs_, e)),                                         \
		.access = _CONCAT(access_, e),                                                     \
		.access_len = ARRAY_SIZE(_CONCAT(access_, e)),                                     \
		.block_size = MEM_BLOCK(e),                                                        \
		.first = MEM_OFFSET(e) / MEM_BLOCK(e),                                             \
		.count = MEM_SIZE(e) / MEM_BLOCK(e),                                               \
		.in_domain = CTRL_IN_DOMAIN(MEM_CTRL(e)),                                          \
		.enclave = DT_PROP(MEM_CTRL(e), infineon_secure_enclave),                          \
	},

#if DT_NODE_EXISTS(MEM_GROUP)
DT_FOREACH_CHILD(MEM_GROUP, MEM_DEFINE)
static const struct mem_entry mem_entries[] = {DT_FOREACH_CHILD(MEM_GROUP, MEM_ENTRY)};
#else
static const struct mem_entry mem_entries[0];
#endif

/* The RRAM's controller is the secure enclave's. It is asked to set a run
 * of blocks for one context.
 */
static int mpc_apply_enclave(uint32_t block_size, uint32_t first, uint32_t count, uint8_t pc,
			     uint8_t attr)
{
	ifx_se_mpc_rot_cfg_crc_t request = {
		.mpc_config = {
			.addr_offset = first * block_size,
			.size = count * block_size,
			.region_size = IFX_SE_MPC_SIZE_4KB,
			.pc = (ifx_se_mpc_prot_context_t)pc,
			.secure = (ifx_se_mpc_sec_attr_t)(((attr & IFX_ACC_NS) != 0U) ? 1 : 0),
			.access = (ifx_se_mpc_access_attr_t)((attr & IFX_ACC_RW) >> 1),
		},
	};

	ifx_se_status_t status;

	request.crc = IFX_CRC32_CALC((uint8_t *)&request, sizeof(request) - sizeof(request.crc));

	status = ifx_se_mpc_config_rot_mpc_struct(&request, IFX_SE_NULL_CTX);
	if (!IFX_SE_IS_STATUS_SUCCESS(status)) {
		return -EIO;
	}

	return 0;
}

static int mpc_apply(uintptr_t mpc, uint32_t block_size, uint32_t first, uint32_t count,
		     uint8_t pc, uint8_t attr)
{
	uint32_t cfg;
	uint32_t ctrl;
	uint32_t block = first;
	uint32_t left = count;

	if (!WAIT_FOR((sys_read32(mpc + MPC_ROT_BLK_CFG) & MPC_ROT_BLK_CFG_INIT_ONGOING) == 0U,
		      MPC_INIT_TIMEOUT_US, k_busy_wait(10))) {
		return -ETIMEDOUT;
	}

	cfg = sys_read32(mpc + MPC_ROT_BLK_CFG);
	if ((1UL << (FIELD_GET(MPC_ROT_BLK_CFG_BLOCK_SIZE, cfg) + 5U)) != block_size) {
		return -EINVAL;
	}

	sys_set_bits(mpc + MPC_CFG, MPC_CFG_RESPONSE);

	ctrl = sys_read32(mpc + MPC_ROT_CTRL);
	sys_write32(ctrl & ~MPC_ROT_CTRL_AUTO_INC, mpc + MPC_ROT_CTRL);
	sys_write32(pc, mpc + MPC_ROT_BLK_PC);

	while (left > 0U) {
		uint32_t pos = block % MPC_BLOCKS_PER_IDX;
		uint32_t n = MIN(left, MPC_BLOCKS_PER_IDX - pos);
		uint32_t lut;

		sys_write32(block / MPC_BLOCKS_PER_IDX, mpc + MPC_ROT_BLK_IDX);
		lut = sys_read32(mpc + MPC_ROT_BLK_LUT);
		for (uint32_t i = pos; i < pos + n; i++) {
			lut &= ~(0xFUL << (i * MPC_BLOCK_BITS));
			lut |= (uint32_t)attr << (i * MPC_BLOCK_BITS);
		}
		sys_write32(lut, mpc + MPC_ROT_BLK_LUT);
		if (sys_read32(mpc + MPC_ROT_BLK_LUT) != lut) {
			/* locked, or this context may not change the block */
			sys_write32(ctrl, mpc + MPC_ROT_CTRL);
			return -EPERM;
		}

		block += n;
		left -= n;
	}

	sys_write32(ctrl, mpc + MPC_ROT_CTRL);

	return 0;
}

static int mem_apply(const struct mem_entry *e)
{
	for (uint8_t m = 0U; m < e->num_mpcs; m++) {
		for (uint8_t a = 0U; a < e->access_len; a += 2U) {
			uint8_t role = e->access[a];
			uint8_t attr = e->access[a + 1U];
			int ret;

			if ((role >= IFX_ROLE_COUNT) || ((attr & ~MPC_ATTR_MASK) != 0U)) {
				return -EINVAL;
			}

			if (e->enclave) {
				ret = mpc_apply_enclave(e->block_size, e->first, e->count,
							role_pc[role], attr);
			} else {
				ret = mpc_apply(e->mpcs[m], e->block_size, e->first, e->count,
						role_pc[role], attr);
			}
			if (ret < 0) {
				return ret;
			}
		}
	}

	return 0;
}

/* Takes the contexts of the deny-by-default roles out of every block of
 * every memory. The entries then give them what is listed for them.
 */
static unsigned int mpc_deny(bool in_domain, int *first_error)
{
	unsigned int memories = 0U;

	ARRAY_FOR_EACH_PTR(mpc_ctrls, c) {
		if (c->in_domain != in_domain) {
			continue;
		}

		ARRAY_FOR_EACH(deny_roles, i) {
			int ret;

			if (deny_roles[i] >= IFX_ROLE_COUNT) {
				continue;
			}

			if (c->enclave) {
				ret = mpc_apply_enclave(c->block_size, c->first, c->blocks,
							role_pc[deny_roles[i]], 0U);
			} else {
				ret = mpc_apply(c->base, c->block_size, c->first, c->blocks,
						role_pc[deny_roles[i]], 0U);
			}
			if (ret < 0) {
				LOG_ERR("controller 0x%08lx: context %u not denied (%d)",
					(unsigned long)c->base, role_pc[deny_roles[i]], ret);
				*first_error = (*first_error == 0) ? ret : *first_error;
				continue;
			}
			memories++;
		}
	}

	return memories;
}

/*
 * Peripheral entries: one row per run of regions of each peripheral
 */

struct ppc_row {
	uintptr_t ppc;
	const uint8_t *roles;
	uint16_t first;
	uint16_t count;
	uint8_t num_roles;
	bool in_domain;
};

#define PPC_GROUP DT_INST_CHILD(0, peripherals)

#define PPC_DEFINE(e) static const uint8_t _CONCAT(roles_, e)[] = DT_PROP(e, infineon_access);

/* One row per run of regions of a peripheral group g, for entry e */
#define PPC_ROW(g, prop, idx, e)                                                                   \
	{                                                                                          \
		.ppc = DT_REG_ADDR(DT_PHANDLE_BY_IDX(g, prop, idx)),                               \
		.first = DT_PHA_BY_IDX(g, prop, idx, first),                                       \
		.count = DT_PHA_BY_IDX(g, prop, idx, count),                                       \
		.roles = _CONCAT(roles_, e),                                                       \
		.num_roles = ARRAY_SIZE(_CONCAT(roles_, e)),                                       \
		.in_domain = CTRL_IN_DOMAIN(DT_PHANDLE_BY_IDX(g, prop, idx)),                      \
	},

#define PPC_GROUP_ROWS(e, prop, idx)                                                               \
	DT_FOREACH_PROP_ELEM_VARGS(DT_PHANDLE_BY_IDX(e, prop, idx), infineon_ppc_regions,          \
				   PPC_ROW, e)

#define PPC_ROWS(e) DT_FOREACH_PROP_ELEM(e, infineon_peripherals, PPC_GROUP_ROWS)

#if DT_NODE_EXISTS(PPC_GROUP)
DT_FOREACH_CHILD(PPC_GROUP, PPC_DEFINE)
static const struct ppc_row ppc_rows[] = {DT_FOREACH_CHILD(PPC_GROUP, PPC_ROWS)};
#else
static const struct ppc_row ppc_rows[0];
#endif

struct ppc_ctrl {
	uintptr_t base;
	uint16_t regions;
	bool in_domain;
};

#define PPC_CTRL(node)                                                                             \
	{                                                                                          \
		.base = DT_REG_ADDR(node),                                                         \
		.regions = DT_PROP(node, infineon_region_count),                                   \
		.in_domain = CTRL_IN_DOMAIN(node),                                                 \
	},

static const struct ppc_ctrl ppc_ctrls[] = {DT_FOREACH_STATUS_OKAY(infineon_pse84_ppc, PPC_CTRL)};

/* Takes the contexts of the deny-by-default roles out of every region. The
 * entries then put them back where they are listed. Regions that do not
 * take the change are left alone.
 */
static unsigned int ppc_deny(bool in_domain)
{
	uint32_t deny = 0U;
	unsigned int changed = 0U;

	ARRAY_FOR_EACH(deny_roles, i) {
		if (deny_roles[i] < IFX_ROLE_COUNT) {
			deny |= BIT(role_pc[deny_roles[i]]);
		}
	}

	if (deny == 0U) {
		return 0U;
	}

	ARRAY_FOR_EACH_PTR(ppc_ctrls, c) {
		if (c->in_domain != in_domain) {
			continue;
		}

		for (uint32_t region = 0U; region < c->regions; region++) {
			uint32_t mask = sys_read32(c->base + PPC_PC_MASK(region));

			if ((mask & deny) != 0U) {
				sys_write32(mask & ~deny, c->base + PPC_PC_MASK(region));
				changed++;
			}
		}
	}

	return changed;
}

static int ppc_region_apply(uintptr_t ppc, uint32_t region, uint32_t pc_mask, bool non_secure)
{
	uint32_t bit = BIT(region % 32U);
	uint32_t mask = (sys_read32(ppc + PPC_PC_MASK(region)) & PPC_PC_BOOT) | pc_mask;

	uint32_t self = BIT(role_pc[IFX_ROLE_CM33_S]);

	/* Three steps. The contexts are narrowed first, so that the region is
	 * never non-secure under its old, wider mask, and stays as it was if
	 * it is locked. This image's own context stays in until the
	 * attributes are written: they only take while the writer still has
	 * access to the region. Then its context goes too, unless listed.
	 */
	sys_write32(mask | self, ppc + PPC_PC_MASK(region));

	/* A region the boot ROM locked does not take the change. */
	if (((sys_read32(ppc + PPC_PC_MASK(region)) ^ (mask | self)) & PPC_PC_CHECK) != 0U) {
		return -EPERM;
	}

	if (non_secure) {
		sys_set_bits(ppc + PPC_NS_ATT(region), bit);
	} else {
		sys_clear_bits(ppc + PPC_NS_ATT(region), bit);
	}

	/* Unprivileged code of the owners may use the region. */
	sys_set_bits(ppc + PPC_S_P_ATT(region), bit);
	sys_set_bits(ppc + PPC_NS_P_ATT(region), bit);

	sys_write32(mask, ppc + PPC_PC_MASK(region));

	/* Not every region has the attribute: GPIO ports and their pin mux
	 * keep it clear, and their pins are secure or non-secure one by one.
	 */
	if (((sys_read32(ppc + PPC_NS_ATT(region)) & bit) != 0U) != non_secure) {
		LOG_DBG("controller 0x%08lx: region %u has no non-secure attribute",
			(unsigned long)ppc, region);
	}

	return 0;
}

/* The clock blocks images may share, and whether each is open now: see
 * infineon_pse84_alias.h.
 */
uint8_t ifx_pse84_pclk_ns;
uint8_t ifx_pse84_group_ns[2];

#define PPC_IS_1(ppc) ((ppc) == DT_REG_ADDR(DT_NODELABEL(ppc1)))

static void shared_clock_note(uintptr_t ppc, uint32_t region, bool non_secure)
{
	uint32_t inst = PPC_IS_1(ppc) ? 1U : 0U;
	uint32_t pclk = (inst == 1U) ? IFX_PPC1_PERI_PCLK1_MAIN : IFX_PPC0_PERI_PCLK0_MAIN;
	uint32_t group0 = (inst == 1U) ? IFX_PPC1_GR0_GROUP : IFX_PPC0_GR0_GROUP;
	uint32_t groups = (inst == 1U) ? 5U : 6U;

	if (region == pclk) {
		WRITE_BIT(ifx_pse84_pclk_ns, inst, non_secure);
	} else if ((region >= group0) && (region < (group0 + groups))) {
		WRITE_BIT(ifx_pse84_group_ns[inst], region - group0, non_secure);
	}
}

static int ppc_apply(const struct ppc_row *r, unsigned int *regions)
{
	uint32_t pc_mask = 0U;
	bool non_secure = false;
	int first_error = 0;

	for (uint8_t i = 0U; i < r->num_roles; i++) {
		uint8_t role = r->roles[i];

		if (role >= IFX_ROLE_COUNT) {
			return -EINVAL;
		}

		pc_mask |= BIT(role_pc[role]);
		/* A master of the non-secure world needs the region non-secure. */
		non_secure |= (role == IFX_ROLE_CM33_NS) || (role == IFX_ROLE_CM55);
	}

	for (uint32_t region = r->first; region < (uint32_t)r->first + r->count; region++) {
		int ret = ppc_region_apply(r->ppc, region, pc_mask, non_secure);

		if (ret < 0) {
			LOG_ERR("controller 0x%08lx: region %u not set (%d), mask 0x%02x",
				(unsigned long)r->ppc, region, ret,
				sys_read32(r->ppc + PPC_PC_MASK(region)));
			first_error = (first_error == 0) ? ret : first_error;
			continue;
		}
		shared_clock_note(r->ppc, region, non_secure);
		(*regions)++;
	}

	return first_error;
}

/* Applies the entries behind controllers in the power domain, or the ones
 * behind always-on controllers. An entry that fails does not stop the
 * others: an image that lost one peripheral is easier to diagnose than one
 * that lost everything after it.
 */
static int protection_apply(bool in_domain)
{
	unsigned int ranges = 0U;
	unsigned int regions = 0U;
	unsigned int denied;
	unsigned int mem_denied;
	int first_error = 0;

	mem_denied = mpc_deny(in_domain, &first_error);

	ARRAY_FOR_EACH_PTR(mem_entries, e) {
		int ret;

		if (e->in_domain != in_domain) {
			continue;
		}

		ret = mem_apply(e);
		if (ret < 0) {
			LOG_ERR("controller 0x%08lx: blocks %u+%u not set (%d)",
				(unsigned long)e->mpcs[0], e->first, e->count, ret);
			first_error = (first_error == 0) ? ret : first_error;
			continue;
		}
		ranges++;
	}

	denied = ppc_deny(in_domain);

	ARRAY_FOR_EACH_PTR(ppc_rows, r) {
		int ret;

		if (r->in_domain != in_domain) {
			continue;
		}

		ret = ppc_apply(r, &regions);
		first_error = (first_error == 0) ? ret : first_error;
	}

	LOG_INF("%u memory regions, %u peripheral regions protected; denied by default: %u "
		"memories, %u peripheral regions (%s)",
		ranges, regions, mem_denied, denied, in_domain ? "power domain" : "always on");

	return first_error;
}

static int protection_pm_action(const struct device *dev, enum pm_device_action action)
{
	ARG_UNUSED(dev);

	switch (action) {
	case PM_DEVICE_ACTION_TURN_ON:
		return protection_apply(true);
	case PM_DEVICE_ACTION_TURN_OFF:
		/* The application subsystem's controller comes back as boot
		 * code left it, its clock blocks secure.
		 */
		WRITE_BIT(ifx_pse84_pclk_ns, 1, false);
		ifx_pse84_group_ns[1] = 0U;
		return 0;
	case PM_DEVICE_ACTION_RESUME:
	case PM_DEVICE_ACTION_SUSPEND:
		return 0;
	default:
		return -ENOTSUP;
	}
}

/* What is always on is set before any driver that depends on it. */
static int protection_early(void)
{
	return protection_apply(false);
}

SYS_INIT(protection_early, PRE_KERNEL_1, 0);

static int protection_init(const struct device *dev)
{
	return pm_device_driver_init(dev, protection_pm_action);
}

PM_DEVICE_DT_INST_DEFINE(0, protection_pm_action);
DEVICE_DT_INST_DEFINE(0, protection_init, PM_DEVICE_DT_INST_GET(0), NULL, NULL, POST_KERNEL,
		      CONFIG_INFINEON_PSE84_PROTECTION_INIT_PRIORITY, NULL);

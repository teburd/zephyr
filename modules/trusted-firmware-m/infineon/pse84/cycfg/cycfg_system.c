/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 *
 * The protection tables TF-M applies at boot, in the form a ModusToolbox
 * design generates them, from the infineon,pse84-protection node of the
 * Zephyr non-secure image's devicetree. TF-M applies each table in order,
 * so an entry that names a region again decides it.
 *
 * Memory: one row per role of each entry, after rows that take the roles of
 * infineon,deny-by-default out of every memory.
 *
 * Peripherals: one table per controller with a row per run of regions of
 * each entry. Every region TF-M is to set has to be in an entry, so a role
 * gets only what an entry gives it.
 *
 * SAU: the node's non-secure address ranges, next to TF-M's secure gateway
 * region.
 *
 * Without the node, the tables are those of TF-M's default design.
 */

#include "cycfg_system.h"

#include "ifx_zephyr_dt.h"
#include <zephyr/dt-bindings/misc/infineon-pse84-protection.h>

#define PROTECTION DT_COMPAT_GET_ANY_STATUS_OKAY(infineon_pse84_protection)

#if !DT_HAS_COMPAT_STATUS_OKAY(infineon_pse84_protection)

#include "cycfg_system_stock.inc"

#else

#define MEM_GROUP DT_CHILD(PROTECTION, memory)
#define PPC_GROUP DT_CHILD(PROTECTION, peripherals)

#if !DT_NODE_EXISTS(MEM_GROUP) || !DT_NODE_EXISTS(PPC_GROUP)
#error "protection: TF-M needs the memory and the peripherals group of the node"
#endif

_Static_assert(DT_PROP_LEN(PROTECTION, infineon_role_contexts) == IFX_ROLE_COUNT,
	       "protection: infineon,role-contexts has one context per role");

/* The protection context of a role */
#define ROLE_CONTEXT(role) DT_PROP_BY_IDX(PROTECTION, infineon_role_contexts, role)

/* 1 for the first cell of a <role access> pair */
#define PAIR_FIRST_0  1
#define PAIR_FIRST_1  0
#define PAIR_FIRST_2  1
#define PAIR_FIRST_3  0
#define PAIR_FIRST_4  1
#define PAIR_FIRST_5  0
#define PAIR_FIRST_6  1
#define PAIR_FIRST_7  0
#define PAIR_FIRST_8  1
#define PAIR_FIRST_9  0
#define PAIR_FIRST_10 1
#define PAIR_FIRST_11 0
#define PAIR_FIRST(i) UTIL_CAT(PAIR_FIRST_, i)

/*
 * Memory
 */

#define MEM_CTRL(e, i)   DT_PHANDLE_BY_IDX(e, infineon_controllers, i)
#define MEM_ADDR(e)      DT_REG_ADDR(DT_PHANDLE(e, infineon_region))
#define MEM_SIZE(e)      DT_REG_SIZE(DT_PHANDLE(e, infineon_region))
#define MEM_OFFSET(e, i) (MEM_ADDR(e) & DT_PROP(MEM_CTRL(e, i), infineon_address_mask))
#define MEM_BLOCK(e, i)  DT_PROP(MEM_CTRL(e, i), infineon_block_size)
#define MEM_ACCESS(e, i) DT_PROP_BY_IDX(e, infineon_access, i)

#define MEM_REGIONS(e) UTIL_CAT(mem_regions_, e)
#define MEM_CFG(e, i)  UTIL_CAT(UTIL_CAT(UTIL_CAT(mem_cfg_, e), _), i)

#define MEM_REGION_CHECK(e, prop, i)                                                               \
	_Static_assert((MEM_OFFSET(e, i) % MEM_BLOCK(e, i)) == 0 &&                                \
			       (MEM_SIZE(e) % MEM_BLOCK(e, i)) == 0,                               \
		       "protection: a memory region is not whole blocks of its memory");           \
	_Static_assert(MEM_OFFSET(e, i) >= DT_PROP_OR(MEM_CTRL(e, i), infineon_first_offset, 0),   \
		       "protection: a memory region starts in the part boot code keeps");          \
	_Static_assert(MEM_OFFSET(e, i) + MEM_SIZE(e) <=                                           \
			       DT_PROP(MEM_CTRL(e, i), infineon_memory_size),                      \
		       "protection: a memory region does not fit in its memory");

#define MEM_REGION(e, prop, i)                                                                     \
	{                                                                                          \
		.base = (MPC_Type *)DT_REG_ADDR(MEM_CTRL(e, i)),                                   \
		.offset = MEM_OFFSET(e, i),                                                        \
		.size = MEM_SIZE(e),                                                               \
	},

/* One row of the table per <role access> pair, and not one per entry: for
 * the contexts a row names, TF-M adds its own context to those that may
 * read or write whenever any of them may. A pair by itself stays as it is
 * written.
 */
#define MEM_CFG_DEFINE(e, i)                                                                       \
	static const cy_stc_mpc_rot_cfg_t MEM_CFG(e, i)[] = {{                                     \
		.pc = (cy_en_mpc_prot_context_t)ROLE_CONTEXT(MEM_ACCESS(e, i)),                    \
		.secure = ((MEM_ACCESS(e, UTIL_INC(i)) & IFX_ACC_NS) != 0) ? CY_MPC_NON_SECURE     \
									   : CY_MPC_SECURE,        \
		.access = (cy_en_mpc_access_attr_t)((MEM_ACCESS(e, UTIL_INC(i)) & IFX_ACC_RW) >>   \
						    1),                                            \
	}};

#define MEM_CFG_DEFINES(e, prop, i) COND_CODE_1(PAIR_FIRST(i), (MEM_CFG_DEFINE(e, i)), ())

#define MEM_DEFINE(e)                                                                              \
	_Static_assert((DT_PROP_LEN(e, infineon_access) % 2) == 0 &&                               \
			       DT_PROP_LEN(e, infineon_access) <= 12,                              \
		       "protection: a memory entry has up to six <role access> pairs");            \
	DT_FOREACH_PROP_ELEM(e, infineon_controllers, MEM_REGION_CHECK)                            \
	static const cy_stc_mpc_regions_t MEM_REGIONS(e)[] = {                                     \
		DT_FOREACH_PROP_ELEM(e, infineon_controllers, MEM_REGION)};                        \
	DT_FOREACH_PROP_ELEM(e, infineon_access, MEM_CFG_DEFINES)

#define MEM_DOMAIN_ROW(e, i)                                                                       \
	{                                                                                          \
		.regions = MEM_REGIONS(e),                                                         \
		.region_count = ARRAY_SIZE(MEM_REGIONS(e)),                                        \
		.cfg = MEM_CFG(e, i),                                                              \
		.cfg_count = ARRAY_SIZE(MEM_CFG(e, i)),                                            \
	},

#define MEM_DOMAIN_ROWS(e, prop, i) COND_CODE_1(PAIR_FIRST(i), (MEM_DOMAIN_ROW(e, i)), ())
#define MEM_DOMAIN(e)               DT_FOREACH_PROP_ELEM(e, infineon_access, MEM_DOMAIN_ROWS)

DT_FOREACH_CHILD(MEM_GROUP, MEM_DEFINE)

/* The roles that only get what an entry gives them lose every block of
 * every memory first, as far as the controller lets its blocks be set.
 */
#if DT_NODE_HAS_PROP(PROTECTION, infineon_deny_by_default)

#define DENY_CFG_ROW(node, prop, i)                                                                \
	{                                                                                          \
		.pc = (cy_en_mpc_prot_context_t)ROLE_CONTEXT(DT_PROP_BY_IDX(node, prop, i)),       \
		.secure = CY_MPC_SECURE,                                                           \
		.access = CY_MPC_ACCESS_DISABLED,                                                  \
	},

static const cy_stc_mpc_rot_cfg_t deny_cfg[] = {
	DT_FOREACH_PROP_ELEM(PROTECTION, infineon_deny_by_default, DENY_CFG_ROW)};

#define DENY_REGION(c) UTIL_CAT(deny_region_, c)
#define DENY_FIRST(c)  DT_PROP_OR(c, infineon_first_offset, 0)

#define DENY_DEFINE(c)                                                                             \
	static const cy_stc_mpc_regions_t DENY_REGION(c)[] = {{                                    \
		.base = (MPC_Type *)DT_REG_ADDR(c),                                                \
		.offset = DENY_FIRST(c),                                                           \
		.size = DT_PROP(c, infineon_memory_size) - DENY_FIRST(c),                          \
	}};

#define DENY_DOMAIN(c)                                                                             \
	{                                                                                          \
		.regions = DENY_REGION(c),                                                         \
		.region_count = ARRAY_SIZE(DENY_REGION(c)),                                        \
		.cfg = deny_cfg,                                                                   \
		.cfg_count = ARRAY_SIZE(deny_cfg),                                                 \
	},

DT_FOREACH_STATUS_OKAY(infineon_pse84_mpc, DENY_DEFINE)

#else
#define DENY_DOMAIN(c)
#endif

const cy_stc_mpc_unified_t unified_mpc_domains[] = {
	DT_FOREACH_STATUS_OKAY(infineon_pse84_mpc, DENY_DOMAIN)
	DT_FOREACH_CHILD(MEM_GROUP, MEM_DOMAIN)
};

const size_t unified_mpc_domains_count = ARRAY_SIZE(unified_mpc_domains);

/* A violation is a bus error. The RRAM's controller is the secure enclave's
 * and answers that way already.
 */
#define RESPONSE(c)                                                                                \
	COND_CODE_1(DT_PROP(c, infineon_secure_enclave), (),                                       \
		    ({.base = (MPC_Type *)DT_REG_ADDR(c), .response = CY_MPC_BUS_ERR},))

const cy_stc_mpc_resp_cfg_t cy_response_mpcs[] = {
	DT_FOREACH_STATUS_OKAY(infineon_pse84_mpc, RESPONSE)};

const size_t cy_response_mpcs_count = ARRAY_SIZE(cy_response_mpcs);

#if defined(COMPONENT_SECURE_DEVICE) && defined(COMPONENT_MW_MTB_SRF)

/* What the request framework may be handed from the non-secure world: a
 * region is secure when no role reaches it with non-secure transfers.
 */
#define SRF_NON_SECURE(e, prop, i)                                                                 \
	COND_CODE_1(PAIR_FIRST(i), (0), (((MEM_ACCESS(e, i)) & IFX_ACC_NS) != 0))

#define SRF_RANGE(e)                                                                               \
	{                                                                                          \
		.start = (void *)(MEM_ADDR(e) & ~0x10000000UL),                                    \
		.length = MEM_SIZE(e),                                                             \
		.is_secure = !(DT_FOREACH_PROP_ELEM_SEP(e, infineon_access, SRF_NON_SECURE,        \
							(||))),                                    \
	},

static const mtb_srf_protection_range_s_t srf_ranges[] = {DT_FOREACH_CHILD(MEM_GROUP, SRF_RANGE)};

const mtb_srf_memory_protection_s_t mtb_srf_memory_protection_s[] = {
	{
		.ranges = srf_ranges,
		.size = ARRAY_SIZE(srf_ranges),
	},
};

const uint8_t mtb_srf_protection_range_s_count = ARRAY_SIZE(mtb_srf_memory_protection_s);

#endif

/*
 * Peripherals
 */

/* Boot code keeps context 1 for itself, and TF-M's tables leave it in. */
#define PC_KEEP (1U << 1)

/* Region numbers of the second controller start here (cy_en_prot_region_t). */
#define PPC1_REGION_BASE 0x10000000U

#define ROLE_PC(node, prop, idx) (1U << ROLE_CONTEXT(DT_PROP_BY_IDX(node, prop, idx)))

/* A master of the non-secure world needs the region non-secure. */
#define ROLE_IS_NS(node, prop, idx)                                                                \
	((DT_PROP_BY_IDX(node, prop, idx) == IFX_ROLE_CM33_NS) ||                                  \
	 (DT_PROP_BY_IDX(node, prop, idx) == IFX_ROLE_CM55))

#define RUN_CTRL(g, ridx)    DT_PHANDLE_BY_IDX(g, infineon_ppc_regions, ridx)
#define RUN_IS_PPC1(g, ridx) DT_SAME_NODE(RUN_CTRL(g, ridx), DT_NODELABEL(ppc1))
#define RUN_FIRST(g, ridx)   DT_PHA_BY_IDX(g, infineon_ppc_regions, ridx, first)
#define RUN_COUNT(g, ridx)   DT_PHA_BY_IDX(g, infineon_ppc_regions, ridx, count)

#define RUN_NAME_(e, gidx, ridx) regions_##e##_##gidx##_##ridx
#define RUN_NAME(e, gidx, ridx)  RUN_NAME_(e, gidx, ridx)
#define ATTR_NAME(e)             UTIL_CAT(attr_, e)

#define RUN_REGION(i, g, ridx)                                                                     \
	(cy_en_prot_region_t)((RUN_IS_PPC1(g, ridx) ? PPC1_REGION_BASE : 0U) +                     \
			      RUN_FIRST(g, ridx) + (i))

/* The regions of one run of one peripheral of one entry */
#define RUN_DEFINE(g, prop, ridx, e, gidx)                                                         \
	static const cy_en_prot_region_t RUN_NAME(e, gidx, ridx)[] = {                             \
		LISTIFY(RUN_COUNT(g, ridx), RUN_REGION, (,), g, ridx)};

#define GROUP_DEFINE(e, prop, gidx)                                                                \
	DT_FOREACH_PROP_ELEM_VARGS(DT_PHANDLE_BY_IDX(e, prop, gidx), infineon_ppc_regions,         \
				   RUN_DEFINE, e, gidx)

/* A region of the non-secure world is its own to divide between privileged
 * and unprivileged code. A region that stays secure is for privileged code.
 */
#define ENTRY_IS_NS(e) (DT_FOREACH_PROP_ELEM_SEP(e, infineon_access, ROLE_IS_NS, (||)))

#define ENTRY_DEFINE(e)                                                                            \
	static const cy_stc_ppc_attribute_t ATTR_NAME(e) = {                                       \
		.pcMask = PC_KEEP |                                                                \
			  (DT_FOREACH_PROP_ELEM_SEP(e, infineon_access, ROLE_PC, (|))),            \
		.secAttribute = ENTRY_IS_NS(e) ? CY_PPC_NON_SECURE : CY_PPC_SECURE,                \
		.privAttribute = ENTRY_IS_NS(e) ? CY_PPC_NONPRIV : CY_PPC_PRIV,                    \
	};                                                                                         \
	DT_FOREACH_PROP_ELEM(e, infineon_peripherals, GROUP_DEFINE)

DT_FOREACH_CHILD(PPC_GROUP, ENTRY_DEFINE)

/* TF-M's partition table names the regions a partition's own peripherals
 * are in. They are the groups TF-M's entry lists for those partitions.
 */
#define GROUP_REGIONS(g, prop, ridx) LISTIFY(RUN_COUNT(g, ridx), RUN_REGION, (,), g, ridx),

const cy_en_prot_region_t TFM_SP_CRYPTO_ppc_0_regions[] = {DT_FOREACH_PROP_ELEM(
	DT_NODELABEL(ppc_tfm_crypto), infineon_ppc_regions, GROUP_REGIONS)};
const cy_en_prot_region_t TFM_SP_INITIAL_ATTESTATION_ppc_0_regions[] = {DT_FOREACH_PROP_ELEM(
	DT_NODELABEL(ppc_tfm_attestation), infineon_ppc_regions, GROUP_REGIONS)};

_Static_assert(ARRAY_SIZE(TFM_SP_CRYPTO_ppc_0_regions) == TFM_SP_CRYPTO_ppc_0_REGION_COUNT,
	       "ppc_tfm_crypto does not match TF-M's crypto partition");
_Static_assert(ARRAY_SIZE(TFM_SP_INITIAL_ATTESTATION_ppc_0_regions) ==
		       TFM_SP_INITIAL_ATTESTATION_ppc_0_REGION_COUNT,
	       "ppc_tfm_attestation does not match TF-M's attestation partition");

/* Every run is a row in the table of both controllers, and empty in the one
 * it does not belong to.
 */
#define RUN_ROW(g, prop, ridx, e, gidx, ppc1)                                                      \
	{                                                                                          \
		.regions = RUN_NAME(e, gidx, ridx),                                                \
		.region_count = (RUN_IS_PPC1(g, ridx) == (ppc1)) ? RUN_COUNT(g, ridx) : 0U,        \
		.cfg = &ATTR_NAME(e),                                                              \
	},

/* The outer and the inner loop must not be the same macro, so the controller
 * is chosen by name and not passed down as an argument of the outer loop.
 */
#define GROUP_ROWS_0(e, prop, gidx)                                                                \
	DT_FOREACH_PROP_ELEM_VARGS(DT_PHANDLE_BY_IDX(e, prop, gidx), infineon_ppc_regions,         \
				   RUN_ROW, e, gidx, 0)
#define GROUP_ROWS_1(e, prop, gidx)                                                                \
	DT_FOREACH_PROP_ELEM_VARGS(DT_PHANDLE_BY_IDX(e, prop, gidx), infineon_ppc_regions,         \
				   RUN_ROW, e, gidx, 1)

#define ENTRY_ROWS_0(e) DT_FOREACH_PROP_ELEM(e, infineon_peripherals, GROUP_ROWS_0)
#define ENTRY_ROWS_1(e) DT_FOREACH_PROP_ELEM(e, infineon_peripherals, GROUP_ROWS_1)

const cy_stc_ppc_cfg_t cycfg_ppc_0_domains_config[] = {DT_FOREACH_CHILD(PPC_GROUP, ENTRY_ROWS_0)};
const cy_stc_ppc_cfg_t cycfg_ppc_1_domains_config[] = {DT_FOREACH_CHILD(PPC_GROUP, ENTRY_ROWS_1)};

const size_t cycfg_ppc_0_domains_count = ARRAY_SIZE(cycfg_ppc_0_domains_config);
const size_t cycfg_ppc_1_domains_count = ARRAY_SIZE(cycfg_ppc_1_domains_config);

/*
 * SAU. TF-M's table has room for three ranges and its own secure gateway
 * region, which it programs last.
 */

_Static_assert(DT_PROP_LEN(PROTECTION, infineon_sau_regions) == 6,
	       "protection: infineon,sau-regions is three <base size> pairs");

#define SAU_DT_BASE(n) DT_PROP_BY_IDX(PROTECTION, infineon_sau_regions, UTIL_X2(n))
#define SAU_DT_SIZE(n) DT_PROP_BY_IDX(PROTECTION, infineon_sau_regions, UTIL_INC(UTIL_X2(n)))

/* TF-M programs base and base + size - 1 as they are, and only checks them
 * with assertions that are compiled out. A size of 0 would make everything
 * non-secure, and the SAU works in units of 32 bytes.
 */
#define SAU_DT_CHECK(n, _)                                                                         \
	_Static_assert(SAU_DT_SIZE(n) != 0 && (SAU_DT_BASE(n) % 32) == 0 &&                        \
			       (SAU_DT_SIZE(n) % 32) == 0,                                         \
		       "protection: an infineon,sau-regions range is empty or not in units of 32")
LISTIFY(3, SAU_DT_CHECK, (;));

#define SAU_DT_RANGE(n, _)                                                                         \
	{                                                                                          \
		.reg_num = n,                                                                      \
		.base_addr = SAU_DT_BASE(n),                                                       \
		.size = SAU_DT_SIZE(n),                                                            \
		.nsc = false,                                                                      \
	}

const cy_stc_sau_config_t SAU_config[4] = {
	LISTIFY(3, SAU_DT_RANGE, (,)),
	{
		.reg_num = 3U,
		.base_addr = NSC_START_ADDRESS,
		.size = NSC_SIZE,
		.nsc = true,
	},
};

#endif /* DT_HAS_COMPAT_STATUS_OKAY(infineon_pse84_protection) */

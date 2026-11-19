/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
 * SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_MFD_INFINEON_SCB_H_
#define ZEPHYR_INCLUDE_DRIVERS_MFD_INFINEON_SCB_H_

#include <zephyr/devicetree.h>
#include <zephyr/sys/util.h>

/**
 * @file
 * @brief Devicetree helpers shared by the Infineon SCB mode drivers.
 *
 * A Serial Communication Block can act as a UART, an I2C or a SPI controller.
 * The mode a board picks is described in one of two shapes:
 *
 * Preferred - the mode is a child of the SCB it claims. The SCB keeps its
 * "infineon,scb" compatible, so the IP revision stays visible, and it owns the
 * properties that belong to the block rather than to the mode:
 *
 *     scb5: scb@40650000 {
 *             compatible = "infineon,mxscb-1.0", "infineon,scb";
 *             reg = <0x40650000 0x10000>;
 *             interrupts = <46 6>;
 *             clk-dst = <0x5>;
 *
 *             scb5_uart: uart {
 *                     compatible = "infineon,scb-uart";
 *             };
 *     };
 *
 * A mode child covers the same registers as the block and so carries no 'reg'
 * of its own. The SCB node keeps the cell counts an i2c or spi controller
 * needs, so that the deprecated shape below still validates as a bus.
 *
 * Deprecated - the board overrides 'compatible' on the SCB node itself, so the
 * one node is both block and mode. This drops "infineon,scb" (and the revision
 * compatible with it), and cannot express "only one mode at a time" in the
 * devicetree. It is still accepted so that out-of-tree boards keep building.
 *
 * IFX_SCB_HW_NODE() resolves to whichever node carries the block-level
 * properties, so a driver can read them the same way in both shapes. Reading
 * them does not depend on the SCB's own status, so a board selects a mode by
 * enabling the child alone.
 */

/** @brief 1 if @p node_id is a mode child of an SCB, 0 if it is a flat node. */
#define IFX_SCB_HAS_PARENT(node_id) DT_NODE_HAS_COMPAT(DT_PARENT(node_id), infineon_scb)

/** @brief The node holding the block-level properties for mode node @p node_id. */
#define IFX_SCB_HW_NODE(node_id)                                                                   \
	COND_CODE_1(IFX_SCB_HAS_PARENT(node_id), (DT_PARENT(node_id)), (node_id))

/** @brief IFX_SCB_HW_NODE() for instance @p inst of the current compatible. */
#define IFX_SCB_INST_HW_NODE(inst) IFX_SCB_HW_NODE(DT_DRV_INST(inst))

/** @brief Base address of the SCB registers for instance @p inst. */
#define IFX_SCB_INST_REG_ADDR(inst) DT_REG_ADDR(IFX_SCB_INST_HW_NODE(inst))

/** @brief Peripheral clock destination of instance @p inst. */
#define IFX_SCB_INST_CLK_DST(inst) DT_PROP(IFX_SCB_INST_HW_NODE(inst), clk_dst)

/** @brief Interrupt number of instance @p inst. */
#define IFX_SCB_INST_IRQN(inst) DT_IRQN(IFX_SCB_INST_HW_NODE(inst))

/** @brief Cell @p cell of the first interrupt of instance @p inst. */
#define IFX_SCB_INST_IRQ(inst, cell) DT_IRQ(IFX_SCB_INST_HW_NODE(inst), cell)

/** @brief Element @p idx of the 'system-interrupts' array of instance @p inst. */
#define IFX_SCB_INST_SYS_INT(inst, idx)                                                            \
	DT_PROP_BY_IDX(IFX_SCB_INST_HW_NODE(inst), system_interrupts, idx)

/**
 * @brief struct ifx_clk_peri initialiser for instance @p inst.
 *
 * IFX_CLK_PERI_DT_INST_SPEC_GET() cannot be used for an SCB mode: it reads
 * both halves from one node, but the peripheral clock destination belongs to
 * the block while the 'clocks' phandle is on the mode.
 */
#define IFX_SCB_INST_CLK_PERI_SPEC(inst)                                                           \
	{                                                                                          \
		.rootclk_id = IFX_SCB_INST_CLK_DST(inst),                                          \
		.div_ord = DT_DEP_ORD(DT_INST_CLOCKS_CTLR(inst)),                                  \
	}

/*
 * Number of instances of the current compatible that are the SCB node itself
 * rather than a child of it. Kconfig cannot express this test, having no view
 * of a node's parent, so a driver warns about the deprecated flat shape with
 * an #if on this instead.
 */
#define IFX_SCB_FLAT_COUNT_ONE(inst)                                                           \
	+COND_CODE_1(IFX_SCB_HAS_PARENT(DT_DRV_INST(inst)), (0), (1))
#define IFX_SCB_ANY_FLAT (0 DT_INST_FOREACH_STATUS_OKAY(IFX_SCB_FLAT_COUNT_ONE))

/*
 * Counting helpers behind IFX_SCB_ASSERT_SINGLE_MODE(). Each enabled child
 * contributes 1 if it claims the block for a mode and 0 otherwise, so the sum
 * over the children is the number of modes selected on that SCB.
 */
#define IFX_SCB_MODE_COUNT_ONE(node_id)                                                            \
	+DT_NODE_HAS_COMPAT(node_id, infineon_scb_uart)                                            \
	+DT_NODE_HAS_COMPAT(node_id, infineon_scb_i2c)                                             \
	+DT_NODE_HAS_COMPAT(node_id, infineon_scb_spi)

/** @brief Number of mode children enabled on SCB @p node_id. */
#define IFX_SCB_MODE_COUNT(node_id)                                                                \
	(0 DT_FOREACH_CHILD_STATUS_OKAY(node_id, IFX_SCB_MODE_COUNT_ONE))

/**
 * @brief Assert that instance @p inst does not share its SCB with another mode.
 *
 * The hardware is one block in one mode, so enabling, say, both the uart and
 * the i2c child of an SCB describes a device that cannot exist. Nothing in the
 * devicetree grammar rules that out, hence the build-time check. Flat nodes are
 * exempt: being the SCB node themselves, they cannot be ambiguous.
 */
#define IFX_SCB_ASSERT_SINGLE_MODE(inst)                                                           \
	BUILD_ASSERT(!IFX_SCB_HAS_PARENT(DT_DRV_INST(inst)) ||                                     \
			     IFX_SCB_MODE_COUNT(DT_INST_PARENT(inst)) <= 1,                        \
		     "Infineon SCB " DT_NODE_FULL_NAME(DT_INST_PARENT(inst))                       \
		     " has more than one mode child enabled; an SCB is a single block "            \
		     "and can only be one of uart/i2c/spi at a time")

#endif /* ZEPHYR_INCLUDE_DRIVERS_MFD_INFINEON_SCB_H_ */

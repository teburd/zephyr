# SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
# SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
#
# SPDX-License-Identifier: Apache-2.0

# The board is the one in this directory. The SoC's CMake also names it,
# and says where the Zephyr tree and the build of the non-secure image are
# (ZEPHYR_BASE, ZEPHYR_BINARY_DIR).
set(IFX_BOARD_PATH "${CMAKE_CURRENT_LIST_DIR}/board" CACHE PATH "Path to board config")

# TF-M builds against the files a ModusToolbox design generates. That
# directory is put together here: the files in cycfg, which are written
# against the devicetree, over the pre-generated files of TF-M's default
# design for what is not taken from the devicetree, which is the external
# flash part. The generated set-up code is left out; board/spe/board_init.c
# takes its place.
set(IFX_GENERATE_BSP_SOURCES OFF CACHE BOOL "Whether to generate BSP sources")
set(ifx_cycfg_dir "${CMAKE_BINARY_DIR}/generated/cycfg")
set(IFX_BSP_GENERATED_FILES_OUTPUT_PATH "${ifx_cycfg_dir}"
    CACHE PATH "BSP code generation output directory." FORCE)

set(ifx_cycfg_tfm_dir ${IFX_PLATFORM_SOURCE_DIR}/board/shared/design/default/GeneratedSource)
file(GLOB ifx_cycfg_sources ${CMAKE_CURRENT_LIST_DIR}/cycfg/*)
file(GLOB ifx_cycfg_tfm_headers ${ifx_cycfg_tfm_dir}/*.h)
list(APPEND ifx_cycfg_sources
    ${ifx_cycfg_tfm_headers}
    ${ifx_cycfg_tfm_dir}/cycfg_protection.c
    ${ifx_cycfg_tfm_dir}/cycfg_qspi_memslot.c
    ${ifx_cycfg_tfm_dir}/cycfg_system.c
)

# A file of cycfg comes before TF-M's file of the same name. Copies are
# made again when a source changes, and what is no longer a source goes.
set(ifx_cycfg_names)
foreach(source IN LISTS ifx_cycfg_sources)
    cmake_path(GET source FILENAME name)
    if(NOT name IN_LIST ifx_cycfg_names)
        list(APPEND ifx_cycfg_names ${name})
        configure_file(${source} ${ifx_cycfg_dir}/${name} COPYONLY)
    endif()
endforeach()

# TF-M's own protection tables, for a devicetree that does not describe
# protection. cycfg_system.c includes them then.
list(APPEND ifx_cycfg_names cycfg_system_stock.inc)
configure_file(${ifx_cycfg_tfm_dir}/cycfg_system.c ${ifx_cycfg_dir}/cycfg_system_stock.inc COPYONLY)

file(GLOB ifx_cycfg_present RELATIVE ${ifx_cycfg_dir} ${ifx_cycfg_dir}/*)
foreach(name IN LISTS ifx_cycfg_present)
    if(NOT name IN_LIST ifx_cycfg_names)
        file(REMOVE ${ifx_cycfg_dir}/${name})
    endif()
endforeach()

include(${IFX_FAMILY_SOURCE_DIR}/config.cmake)

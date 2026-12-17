# SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
# SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
#
# SPDX-License-Identifier: Apache-2.0

add_subdirectory(${IFX_FAMILY_SOURCE_DIR} pse84)

# TF-M looks for the platform's configuration header in the platform
# directory, which is this one. It is TF-M's own.
target_compile_definitions(tfm_config
    INTERFACE
        $<BUILD_INTERFACE:TARGET_CONFIG_HEADER_FILE="${IFX_FAMILY_SOURCE_DIR}/config_tfm_target.h">
)

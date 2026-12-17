# SPDX-FileCopyrightText: Copyright (c) 2026 Infineon Technologies AG,
# SPDX-FileCopyrightText: or an affiliate of Infineon Technologies AG. All rights reserved.
#
# SPDX-License-Identifier: Apache-2.0

if("${SB_CONFIG_REMOTE_BOARD}" STREQUAL "")
  message(FATAL_ERROR "Board ${BOARD} is not supported by this sample")
endif()

ExternalZephyrProject_Add(
  APPLICATION remote
  SOURCE_DIR  ${APP_DIR}/remote
  BOARD       ${SB_CONFIG_REMOTE_BOARD}
)

# The CM33 image starts the CM55 image, so it is configured and flashed
# first.
sysbuild_add_dependencies(CONFIGURE remote ${DEFAULT_IMAGE})
sysbuild_add_dependencies(FLASH remote ${DEFAULT_IMAGE})

set(cm33_overlays)
set(cm33_confs)

if(SB_CONFIG_CM33_RUNS_FROM_RRAM)
  list(APPEND cm33_overlays ${APP_DIR}/rram.overlay)
  list(APPEND cm33_confs ${APP_DIR}/rram.conf)
elseif(SB_CONFIG_CM33_RUNS_FROM_RAM)
  list(APPEND cm33_overlays ${APP_DIR}/ramload.overlay)
  list(APPEND cm33_confs ${APP_DIR}/ramload.conf)
endif()

if(SB_CONFIG_BOOTLOADER_MCUBOOT)
  # Sysbuild makes the CM33 image one of MCUboot's images. The CM55 image is
  # one too, in the same way, and the CM33 image is told where its vector
  # table then is.
  set_config_bool(remote CONFIG_BOOTLOADER_MCUBOOT y)
  set_config_bool(remote CONFIG_MCUBOOT_BOOTLOADER_MODE_SWAP_USING_MOVE y)
  set_config_bool(remote CONFIG_MCUBOOT_GENERATE_UNSIGNED_IMAGE y)
  list(APPEND cm33_overlays ${APP_DIR}/mcuboot.overlay)
endif()

if(cm33_overlays)
  set(${DEFAULT_IMAGE}_EXTRA_DTC_OVERLAY_FILE ${cm33_overlays} CACHE INTERNAL "")
endif()

if(cm33_confs)
  set(${DEFAULT_IMAGE}_EXTRA_CONF_FILE ${cm33_confs} CACHE INTERNAL "")
endif()

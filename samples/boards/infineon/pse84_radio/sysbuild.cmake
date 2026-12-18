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

sysbuild_add_dependencies(CONFIGURE remote ${DEFAULT_IMAGE})
sysbuild_add_dependencies(FLASH remote ${DEFAULT_IMAGE})

# Each radio is a conf and an overlay for the image it is in, and an overlay
# for the CM33 image, which says who may access the radio's peripherals.
set(cm33_confs)
set(cm33_overlays)
# The CM55 image always has a shell, reached through the CM33 image's.
set(cm55_confs ${APP_DIR}/radio/cm55_shell.conf)
set(cm55_overlays)

if("${BOARD_QUALIFIERS}" MATCHES "/ns$")
  set(world tfm)
else()
  set(world secure)
endif()

# The CM55 image never has the crypto block.
list(APPEND cm55_overlays ${APP_DIR}/radio/cm55.overlay)

foreach(radio bt wifi)
  string(TOUPPER ${radio} RADIO)
  if(SB_CONFIG_RADIO_${RADIO}_ON_CM33)
    list(APPEND cm33_confs ${APP_DIR}/radio/${radio}.conf)
    list(APPEND cm33_overlays ${APP_DIR}/radio/${radio}_on.overlay)
    list(APPEND cm55_overlays ${APP_DIR}/radio/${radio}_off.overlay)
    if(EXISTS ${APP_DIR}/radio/${radio}_cm33_${world}.conf)
      list(APPEND cm33_confs ${APP_DIR}/radio/${radio}_cm33_${world}.conf)
    endif()
    if(EXISTS ${APP_DIR}/radio/${radio}_cm33_${world}.overlay)
      list(APPEND cm33_overlays ${APP_DIR}/radio/${radio}_cm33_${world}.overlay)
    endif()
    # Where the board does not describe the radio for the CM33
    if(EXISTS ${APP_DIR}/radio/${radio}_cm33_${BOARD}.overlay)
      list(APPEND cm33_overlays ${APP_DIR}/radio/${radio}_cm33_${BOARD}.overlay)
    endif()
  elseif(SB_CONFIG_RADIO_${RADIO}_ON_CM55)
    list(APPEND cm55_confs ${APP_DIR}/radio/${radio}.conf ${APP_DIR}/radio/${radio}_cm55.conf)
    list(APPEND cm55_overlays ${APP_DIR}/radio/${radio}_on.overlay)
    list(APPEND cm33_overlays ${APP_DIR}/radio/${radio}_off.overlay)
    # Who may access the radio's peripherals. TF-M's own table gives the
    # non-secure world all of them.
    if(EXISTS ${APP_DIR}/radio/${radio}_cm55_${world}.overlay)
      list(APPEND cm33_overlays ${APP_DIR}/radio/${radio}_cm55_${world}.overlay)
    endif()
    set_config_bool(${DEFAULT_IMAGE} CONFIG_RADIO_FWD_${RADIO} y)
  else()
    list(APPEND cm33_overlays ${APP_DIR}/radio/${radio}_off.overlay)
    list(APPEND cm55_overlays ${APP_DIR}/radio/${radio}_off.overlay)
  endif()
endforeach()

# Both radios in one image: the kits' defaults choose one module name for
# Bluetooth and another for Wi-Fi out of the same choice. The Wi-Fi name is
# kept and Bluetooth is given its firmware by path.
if(SB_CONFIG_RADIO_BT_ON_CM33 AND SB_CONFIG_RADIO_WIFI_ON_CM33)
  set(both_image ${DEFAULT_IMAGE})
elseif(SB_CONFIG_RADIO_BT_ON_CM55 AND SB_CONFIG_RADIO_WIFI_ON_CM55)
  set(both_image remote)
endif()

if(DEFINED both_image)
  set(bt_blobs ${ZEPHYR_HAL_INFINEON_MODULE_DIR}/zephyr/blobs/img/bluetooth/firmware)
  if("${BOARD}" STREQUAL "kit_pse84_ai")
    set_config_bool(${both_image} CONFIG_CYW55513_MURATA_2FY_SM y)
    set(bt_fw ${bt_blobs}/COMPONENT_CYW55513/COMPONENT_BTFW_MURATA-2FY/bt_firmware.hcd)
  else()
    set_config_bool(${both_image} CONFIG_CYW55513_MOD_PSE84_SOM y)
    set(bt_fw ${bt_blobs}/COMPONENT_CYW55513/COMPONENT_BTFW/bt_firmware.hcd)
  endif()
  set_config_bool(${both_image} CONFIG_BT_CYW555XX y)
  set_config_string(${both_image} CONFIG_AIROC_CUSTOM_FIRMWARE_HCD_BLOB "${bt_fw}")
endif()

set(${DEFAULT_IMAGE}_EXTRA_CONF_FILE ${cm33_confs} CACHE INTERNAL "")
set(${DEFAULT_IMAGE}_EXTRA_DTC_OVERLAY_FILE ${cm33_overlays} CACHE INTERNAL "")
set(remote_EXTRA_CONF_FILE ${cm55_confs} CACHE INTERNAL "")
set(remote_EXTRA_DTC_OVERLAY_FILE ${cm55_overlays} CACHE INTERNAL "")

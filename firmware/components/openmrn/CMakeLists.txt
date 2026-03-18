# OpenMRN component wrapper for ESP-IDF
#
# This component pulls the necessary OpenMRN source files into the ESP-IDF
# build system.  The OpenMRN source tree is expected at:
#   ${CMAKE_SOURCE_DIR}/lib/OpenMRN
# (i.e. the firmware/lib/OpenMRN git submodule).
#
# Files from platform-specific directories other than esp32/FreeRTOS are
# excluded automatically via the EXCLUDE filters below.

cmake_minimum_required(VERSION 3.16)

set(OPENMRN_BASE "${CMAKE_SOURCE_DIR}/lib/OpenMRN/src")

# ---------------------------------------------------------------------------
# Collect source files
# ---------------------------------------------------------------------------

file(GLOB EXECUTOR_SRCS   "${OPENMRN_BASE}/executor/*.cxx")
file(GLOB OS_SRCS         "${OPENMRN_BASE}/os/*.cxx")
file(GLOB UTILS_SRCS      "${OPENMRN_BASE}/utils/*.cxx")
file(GLOB OPENLCB_SRCS    "${OPENMRN_BASE}/openlcb/*.cxx")
file(GLOB ESP32_SRCS      "${OPENMRN_BASE}/freertos_drivers/esp32/*.cxx"
                          "${OPENMRN_BASE}/freertos_drivers/esp32/*.cpp")
file(GLOB CAN_SRCS        "${OPENMRN_BASE}/can_frame_parser/*.cxx")
file(GLOB DCC_SRCS        "${OPENMRN_BASE}/dcc/*.cxx")

# Remove Linux / macOS / Windows / bare-metal non-ESP files from os/ so they
# don't pull in POSIX headers that are absent in newlib.
set(OS_EXCLUDE_REGEX ".*(LGPL|linux|darwin|macos|win32|mingw|bsd|mbed|pic32|lpc17|lpc23|cc32xx|tiva|nxp|stm32|sam|efm32|s32k|MachineGun|Socket|FD_Set).*")
list(FILTER OS_SRCS EXCLUDE REGEX "${OS_EXCLUDE_REGEX}")

# Also remove test / mock helpers
list(FILTER UTILS_SRCS   EXCLUDE REGEX ".*test.*")
list(FILTER OPENLCB_SRCS EXCLUDE REGEX ".*test.*")

# ---------------------------------------------------------------------------
# Register the component
# ---------------------------------------------------------------------------

idf_component_register(
    SRCS
        ${EXECUTOR_SRCS}
        ${OS_SRCS}
        ${UTILS_SRCS}
        ${OPENLCB_SRCS}
        ${ESP32_SRCS}
        ${CAN_SRCS}
        ${DCC_SRCS}
    INCLUDE_DIRS
        "${OPENMRN_BASE}"
    REQUIRES
        nvs_flash
        esp_wifi
        esp_netif
        esp_event
        driver
        esp_timer
        freertos
        spiffs
        esp_adc
        esp-tls
)

# OpenMRN requires C++14 or later
target_compile_options(${COMPONENT_LIB} PRIVATE
    -std=gnu++17
    -Wno-unused-parameter
    -Wno-missing-field-initializers
    -DESP32
    -DCONFIG_IDF_TARGET_ESP32C6
)

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.3.1)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(WaypointLapZumo C CXX ASM)

pico_sdk_init()

# FreeRTOS SMP, same kernel and settings as the rp2040-freertos-smp-labs template
set(FREERTOS_PORT GCC_RP2040 CACHE STRING "")
set(FREERTOS_HEAP 4 CACHE STRING "")
include(${CMAKE_CURRENT_LIST_DIR}/../FreeRTOS-Kernel/portable/ThirdParty/GCC/RP2040/FreeRTOS_Kernel_import.cmake)
add_library(freertos_config INTERFACE)
target_include_directories(freertos_config INTERFACE ${CMAKE_CURRENT_LIST_DIR}/config)

add_executable(WaypointLapZumo main.c follow.c mcp2515.c motors.c polar.c calib.c
        ../AlphaAngle_Zumo/line_sensors.c ../AlphaAngle_Zumo/alpha.c)

pico_set_program_name(WaypointLapZumo "WaypointLapZumo")
pico_set_program_version(WaypointLapZumo "0.1")

pico_enable_stdio_uart(WaypointLapZumo 0)
pico_enable_stdio_usb(WaypointLapZumo 1)

target_link_libraries(WaypointLapZumo
        pico_stdlib
        hardware_spi
        hardware_pwm
        FreeRTOS-Kernel
        FreeRTOS-Kernel-Heap4)

target_include_directories(WaypointLapZumo PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/config
        ${CMAKE_CURRENT_LIST_DIR}/../AlphaAngle_Zumo
)

pico_add_extra_outputs(WaypointLapZumo)

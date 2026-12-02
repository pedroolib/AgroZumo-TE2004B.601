# Generated Cmake Pico project file

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Initialise pico_sdk from installed location
# (note this can come from environment, CMake cache etc)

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
set(PICO_BOARD pico2_w CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(LocalPositioning C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# FreeRTOS SMP on both RP2350 cores. Same kernel as WaypointLap_Zumo; the RP2350 port comes from
# FreeRTOS-Kernel-Community-Supported-Ports at the commit that this kernel version pins.
set(FREERTOS_HEAP 4 CACHE STRING "")
include(${CMAKE_CURRENT_LIST_DIR}/../FreeRTOS-Kernel/portable/ThirdParty/Community-Supported-Ports/GCC/RP2350_ARM_NTZ/FreeRTOS_Kernel_import.cmake)
add_library(freertos_config INTERFACE)
target_include_directories(freertos_config INTERFACE ${CMAKE_CURRENT_LIST_DIR}/config)

# The tone detector comes from RetoMicPDS/pds_pico, which stays the diagnostic firmware (FFT viewer).
set(MIC_SRC ${CMAKE_CURRENT_LIST_DIR}/../RetoMicPDS/pds_pico/src)
add_executable(LocalPositioning main.c mcp2515.c
        ${MIC_SRC}/adc_capture.c ${MIC_SRC}/goertzel.c ${MIC_SRC}/tone_detect.c ${MIC_SRC}/filters.c)

pico_set_program_name(LocalPositioning "LocalPositioning")
pico_set_program_version(LocalPositioning "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(LocalPositioning 0)
pico_enable_stdio_usb(LocalPositioning 1)

# Add the standard library to the build
target_link_libraries(LocalPositioning
        pico_stdlib
        pico_cyw43_arch_lwip_poll
        hardware_spi
        hardware_adc
        hardware_dma
        hardware_irq
        FreeRTOS-Kernel
        FreeRTOS-Kernel-Heap4)

# Add the standard include files to the build
target_include_directories(LocalPositioning PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_LIST_DIR}/config
        ${MIC_SRC}
)

# Add any user requested libraries
target_link_libraries(LocalPositioning 
        
        )

pico_add_extra_outputs(LocalPositioning)


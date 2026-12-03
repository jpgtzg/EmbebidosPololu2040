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

project(RaspberryPiIntegrated C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()
set(FREERTOS_KERNEL_PATH ${CMAKE_CURRENT_LIST_DIR}/FreeRTOS-Kernel)
include(${FREERTOS_KERNEL_PATH}/portable/ThirdParty/GCC/RP2350_ARM_NTZ/FreeRTOS_Kernel_import.cmake)

# Add executable. Default name is the project name, version 0.1

add_executable(RaspberryPiIntegrated RaspberryPiIntegrated.c can_bus.c
        localisation.c webserver.c zumo_cmd.c tone.c mic.c goertzel.c filters.c
        detector.c mcp2515.c vision_parcer.c)

pico_set_program_name(RaspberryPiIntegrated "RaspberryPiIntegrated")
pico_set_program_version(RaspberryPiIntegrated "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(RaspberryPiIntegrated 0)
pico_enable_stdio_usb(RaspberryPiIntegrated 1)

# Add the standard library to the build
target_link_libraries(RaspberryPiIntegrated
        pico_stdlib
        hardware_spi
        hardware_adc
        hardware_dma
        pico_cyw43_arch_lwip_poll
        FreeRTOS-Kernel-Heap4)

# Add the standard include files to the build
target_include_directories(RaspberryPiIntegrated PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_BINARY_DIR}
)

# Embed the web UI files (web/) as byte arrays in web_page.h so they can be
# edited as normal files. CMake re-runs whenever one of them changes.
function(embed_file SRC NAME OUT_VAR)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${SRC})
  file(READ ${SRC} HEX HEX)
  string(LENGTH "${HEX}" HEX_LEN)
  math(EXPR LEN "${HEX_LEN} / 2")
  string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," BYTES "${HEX}")
  set(${OUT_VAR} "static const char ${NAME}[] = {${BYTES}};\n#define ${NAME}_LEN ${LEN}u\n" PARENT_SCOPE)
endfunction()
embed_file(${CMAKE_CURRENT_LIST_DIR}/web/index.html PAGE WEB_PAGE_C)
embed_file(${CMAKE_CURRENT_LIST_DIR}/web/jd_logo.png LOGO WEB_LOGO_C)
embed_file(${CMAKE_CURRENT_LIST_DIR}/web/field.jpg FIELD WEB_FIELD_C)
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/web_page.h
        "// Generated from web/ by CMakeLists.txt. Do not edit.\n"
        "${WEB_PAGE_C}${WEB_LOGO_C}${WEB_FIELD_C}")

pico_add_extra_outputs(RaspberryPiIntegrated)

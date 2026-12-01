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

# Add executable. Default name is the project name, version 0.1

add_executable(LocalPositioning LocalPositioning.c vision_parcer.c mcp2515.c web_ui.c)

pico_set_program_name(LocalPositioning "LocalPositioning")
pico_set_program_version(LocalPositioning "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(LocalPositioning 0)
pico_enable_stdio_usb(LocalPositioning 1)

# Add the standard library to the build
target_link_libraries(LocalPositioning
        pico_stdlib
        hardware_spi)

# Add the standard include files to the build
target_include_directories(LocalPositioning PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
        ${CMAKE_CURRENT_BINARY_DIR}
)

# Embed web/index.html as a byte array (web_page.h) so the page can be edited
# as a normal HTML file. Re-runs whenever index.html changes.
set(WEB_PAGE_SRC ${CMAKE_CURRENT_LIST_DIR}/web/index.html)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${WEB_PAGE_SRC})
file(READ ${WEB_PAGE_SRC} WEB_PAGE_HEX HEX)
string(LENGTH "${WEB_PAGE_HEX}" WEB_PAGE_HEX_LEN)
math(EXPR WEB_PAGE_LEN "${WEB_PAGE_HEX_LEN} / 2")
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," WEB_PAGE_BYTES "${WEB_PAGE_HEX}")
file(WRITE ${CMAKE_CURRENT_BINARY_DIR}/web_page.h
        "// Generated from web/index.html by CMakeLists.txt. Do not edit.\n"
        "static const char PAGE[] = {${WEB_PAGE_BYTES}};\n"
        "#define PAGE_LEN ${WEB_PAGE_LEN}u\n")

# Add any user requested libraries
target_link_libraries(LocalPositioning
        pico_cyw43_arch_lwip_poll
        )

pico_add_extra_outputs(LocalPositioning)


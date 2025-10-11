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
set(sdkVersion 2.1.1)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.1.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)
#include(FreeRTOS_Kernel_import.cmake)

project(lineboardV1 C CXX ASM)

# Set compiler optimisations to -O2 level
add_compile_options(-O2)


# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1
add_executable(lineboardV1 
    src/lineboardV1.c 
    src/multiplexer.c
    #lib/nanopb/linedatapacket.pb.c
    #lib/nanopb/pb_encode.c
    #lib/nanopb/pb_decode.c
    #lib/nanopb/pb_common.c
    src/ws2812.pio
)

# add uLog
add_subdirectory(lib/ulog)

# PIO stuff
set(PIO_SRC ${CMAKE_CURRENT_SOURCE_DIR}/src/ws2812.pio)
set_source_files_properties(${PIO_SRC} PROPERTIES PIO_OUTPUT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/src)
pico_generate_pio_header(${PROJECT_NAME} ${PIO_SRC})

target_compile_options(lineboardV1 PRIVATE -O0 -g)


pico_set_program_name(lineboardV1 "lineboardV1")
pico_set_program_version(lineboardV1 "0.1")

message(STATUS "C Compiler: ${CMAKE_C_COMPILER}")
message(STATUS "C++ Compiler: ${CMAKE_CXX_COMPILER}")



# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(lineboardV1 0)
pico_enable_stdio_usb(lineboardV1 1)

# Add the standard library to the build
target_link_libraries(${PROJECT_NAME}
        pico_stdlib
        #FreeRTOS-Kernel-Heap4
)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wno-unused-parameter -fms-extensions)

# Add the standard include files to the build
target_include_directories(lineboardV1 PUBLIC
        ${CMAKE_CURRENT_LIST_DIR}
        #${CMAKE_CURRENT_LIST_DIR}/lib/nanopb
        ${CMAKE_CURRENT_LIST_DIR}/src
)

# Add any user requested libraries
target_link_libraries(${PROJECT_NAME} 
        pico_i2c_slave
        pico_time
        hardware_i2c
        hardware_watchdog
        hardware_adc
        hardware_irq
        hardware_pio
        hardware_clocks
        hardware_sync
        ulog
)

target_sources(lineboardV1 PRIVATE lib/ulog/ulog.c)   # make sure the implementation is built
target_compile_definitions(lineboardV1 PRIVATE ULOG_ENABLED)  # turn logging on

pico_add_extra_outputs(lineboardV1)


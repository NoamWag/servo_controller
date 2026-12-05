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
set(sdkVersion 2.3.0)
set(toolchainVersion 15_2_Rel1)
set(picotoolVersion 2.3.0)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2 CACHE STRING "Board type")

# Pull in Raspberry Pi Pico SDK (must be before project)
include(pico_sdk_import.cmake)

project(servo_controller C CXX ASM)

# Initialise the Raspberry Pi Pico SDK
pico_sdk_init()

# Add executable. Default name is the project name, version 0.1

add_executable(servo_controller
    servo_controller.c
    comm_manager.c
    motor_manager.c
    motor_controller.c
    log_manager.c
)

pico_generate_pio_header(servo_controller ${CMAKE_CURRENT_LIST_DIR}/motor_sensor.pio)

pico_set_program_name(servo_controller "servo_controller")
pico_set_program_version(servo_controller "0.1")

# Modify the below lines to enable/disable output over UART/USB
pico_enable_stdio_uart(servo_controller 1)
pico_enable_stdio_usb(servo_controller 0)

# Add the standard library to the build
target_link_libraries(servo_controller
    pico_stdlib
    hardware_uart
    hardware_irq
    hardware_pwm
    hardware_pio
    hardware_dma
)

# Add the standard include files to the build
target_include_directories(servo_controller PRIVATE
        ${CMAKE_CURRENT_LIST_DIR}
)

pico_add_extra_outputs(servo_controller)


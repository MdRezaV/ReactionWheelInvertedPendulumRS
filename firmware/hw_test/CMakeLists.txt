cmake_minimum_required(VERSION 3.13)

if(NOT DEFINED PICO_SDK_PATH)
    set(PICO_SDK_PATH $ENV{PICO_SDK_PATH})
endif()
include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(hw_test C CXX ASM)

pico_sdk_init()

add_executable(hw_test main.c)
target_link_libraries(hw_test pico_stdlib hardware_i2c hardware_pwm)

pico_enable_stdio_usb(hw_test 1)
pico_enable_stdio_uart(hw_test 0)

pico_add_extra_outputs(hw_test)

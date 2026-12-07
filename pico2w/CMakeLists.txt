cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico2_w CACHE STRING "Pico board type")
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)

project(stm32server_pico2w C CXX ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

pico_sdk_init()

add_executable(pico2w_bridge pico2w.c)
target_link_libraries(pico2w_bridge
	pico_stdlib
	hardware_adc
	hardware_i2c
	hardware_uart
	pico_i2c_slave
	pico_cyw43_arch_none
)
target_compile_options(pico2w_bridge PRIVATE -Wall -Wextra -Wpedantic)

pico_enable_stdio_usb(pico2w_bridge 1)
pico_enable_stdio_uart(pico2w_bridge 0)
pico_add_extra_outputs(pico2w_bridge)

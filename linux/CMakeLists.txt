cmake_minimum_required(VERSION 3.16)
project(stm32server_linux_client C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

add_executable(linux_client client.c)
target_compile_options(linux_client PRIVATE -Wall -Wextra -Wpedantic)

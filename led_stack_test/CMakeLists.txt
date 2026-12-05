cmake_minimum_required(VERSION 3.20)

# also look for boards in xray-f26/boards (where mainboard lives)
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(led_stack_test)

target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

# fake state machine (main.c) driving the real LED stack code (led_stack.c)
target_sources(app PRIVATE
    src/main.c
    src/led_stack.c
)

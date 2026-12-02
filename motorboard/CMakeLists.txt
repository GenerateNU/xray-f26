cmake_minimum_required(VERSION 3.20)

# also look for boards in xray-f26/boards (where motorboard lives)
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(motorboard)

# lets the compiler find the .h files in src/
target_include_directories(app PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)

# mechanical test: pan + tilt motors (menu in main.c) + IMU + distance sensor (polled)
target_sources(app PRIVATE
    src/main.c
    src/rot_motors.c
    src/imu.c
    src/distance_sensor.c
    src/platform.c
    src/VL53L4CD_api.c
    src/VL53L4CD_calibration.c
)

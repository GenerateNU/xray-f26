
cmake_minimum_required(VERSION 3.20)

# for global installs
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

# populated the $PROJECT_NAME var and this is what the output files are named 
project(firepod)

# ---- WHICH PROGRAM TO BUILD ----
# each test program has its own main(). pick one with -DTEST_APP=<name>:
#   west build -b mainboard app                       -> jog     (default)
#   west build -b mainboard app -- -DTEST_APP=pc_comm -> pc_comm
#   west build -b motorboard app -- -DTEST_APP=deven  -> deven (MOTOR board!)
# switching programs? add -p (pristine) so the old choice isn't cached.
# (jog and pc_comm both use the USB serial port, so they can't run together yet)
set(TEST_APP "jog" CACHE STRING "program to build: jog | pc_comm | deven")

if(TEST_APP STREQUAL "jog")
    # XYZ jogging test (Amy): app -> USB serial -> JOG -> DDA stepgen -> DRV8462s
    target_sources(app PRIVATE
                src/main.c
                src/xyzmotors/motors.c
                src/xyzmotors/motion_planner.c
                src/xyzmotors/jog_commands.c
                src/xyzmotors/jog_serial.c
                src/xyzmotors/diag.c)

elseif(TEST_APP STREQUAL "pc_comm")
    # app <-> main board <-> motor board over CAN, RadEye/Feather data, rescan (Deven)
    target_sources(app PRIVATE
                src/main_main.c
                src/main_to_app.c
                src/main_pcb_can.c)

elseif(TEST_APP STREQUAL "deven")
    # Deven's older test (was his app/src/main.c): Feather on usart3 -> motor board -> CAN.
    # MOTOR BOARD program: usart3 only exists in motorboard.dts, so build with -b motorboard
    target_sources(app PRIVATE
                src/main_deven.c
                src/feather_to_motor.c
                src/motor_pcb_can.c)

else()
    message(FATAL_ERROR "unknown TEST_APP '${TEST_APP}' (use jog, pc_comm or deven)")
endif()

message(STATUS "TEST_APP = ${TEST_APP}")

target_link_directories(app PRIVATE src/xyzmotors)
#[[
Example from my capstone project:
cmake_minimum_required(VERSION 3.22)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(firepod)

# Include dirs so the Bosch API header is visible
target_include_directories(app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/src/bosch/BME68x_SensorAPI
)

# All source files, including the Bosch driver and your stubs
target_sources(app PRIVATE
    src/main.c
    src/sensor_thread.c
    src/lora_thread.c
    src/base_station_thread.c
    src/bme688_stubs.c
    src/bosch/BME68x_SensorAPI/bme68x.c
)
]]

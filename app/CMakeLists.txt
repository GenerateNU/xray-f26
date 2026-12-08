
cmake_minimum_required(VERSION 3.20)

# Motor Board build (-b motorboard) uses its own config: the main board's prj.conf
# turns on USB to the app, which the Motor Board doesn't have.
if(BOARD MATCHES "^motorboard")
    set(CONF_FILE ${CMAKE_CURRENT_SOURCE_DIR}/prj_motorboard.conf)
endif()

# look for the custom boards (mainboard, motorboard) in xray-f26/boards
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# for global installs
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})

# populated the $PROJECT_NAME var and this is what the output files are named 
project(firepod)

if(BOARD MATCHES "^motorboard")
    # ---------------- MOTOR BOARD (-b motorboard) ----------------
    # Deven's Feather -> CAN (main_deven.c is this board's main())
    # + Risha's pan/tilt (rotmotors), driven by PAN/TILT CAN messages
    target_sources(app PRIVATE
                src/main_deven.c
                src/feather_to_motor.c
                src/motor_pcb_can.c
                src/rotmotors/rot_motors.c
                src/rotmotors/rot_fsm.c
                src/rotmotors/rot_armed.c)
else()
    # ---------------- MAIN BOARD (-b mainboard) ----------------
    # app is a predesignated target that zephyr uses
    target_sources(app PRIVATE
                src/main.c
                src/xyzmotors/motors.c
                src/xyzmotors/motion_planner.c
                src/xyzmotors/motion_commands.c
                src/xyzmotors/stepgen.c
                src/xyzmotors/serial_conn.c
                src/xyzmotors/diag.c
                src/xyzmotors/raster.c
                src/xyzmotors/homing.c
                src/xyzmotors/motor_limit.c
                # Deven: RadEye data from the motor board over CAN -> app
                src/main_to_app.c
                src/main_pcb_can.c)

    target_link_directories(app PRIVATE src/xyzmotors)
endif()

# NOT built (each has its own main(), only one main() per image):
#   src/main_main.c   Deven's standalone main board CAN <-> app test
#   (src/main_deven.c is now the Motor Board's main(), above)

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

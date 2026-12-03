// #include <stdio.h>
#include <zephyr/kernel.h>

#include "xyzmotors/motors.h"
#include "xyzmotors/motion_planner.h"
#include "xyzmotors/serial_conn.h"
#include "xyzmotors/raster.h"
//#include "xyzmotors/stepgen.h"
#include "xyzmotors/serial_conn.h"
#include "xyzmotors/motion_commands.h"
#include "xyzmotors/diag.h"

#include <stdio.h>
#include <stdint.h>

// zephyr/device.h is included eventually through kernel.h
#include <zephyr/drivers/gpio.h>


#define USER_NODE DT_PATH(zephyr_user)
static const struct gpio_dt_spec fw_status_pin = GPIO_DT_SPEC_GET(USER_NODE, fwe_status_led_gpios);



int main(void)
{

    gpio_pin_configure_dt(&fw_status_pin, GPIO_OUTPUT_INACTIVE);
    for (int i = 0; i < 3; i++) {          // 3 quick blinks = "I just booted"
        gpio_pin_set_dt(&fw_status_pin, 1);
        k_msleep(100);
        gpio_pin_set_dt(&fw_status_pin, 0);
        k_msleep(100);
    }
    k_msleep(1000);

/*
    ISRs: 
        ISRs will be active thorughout the code and will be alive in any part of the states. 
        used for: limit switches, e-stop, and nfault handling 


    CASE HOMING 
        we begin the homing state, where we calibrate our motors. 
        calibrate from the zmotor --> x motor --> y motor.

        check: are all the motors homed in n time? 
            no? ERROR. 
        
    <EXIT WHEN> HOMING SUCCESS --> CASE IDLE

    CASE IDLE
    we wait until we are given an command from the app 
    we will be using an ISR to look out for a command from the app. 

    <EXIT WHEN> TASK GIVEN --> CASE TASK 

    CASE TASK
        CASE SCAN/JOG:  
            [COMMAND PARSER]
                turns raw serial messages into strucutred formats: 
                    SCAN: 
                        SCAN + face list
                    JOG: 
                        JOG + axis/direction

            <EXIT WHEN> all messages are turned into a structured format --> MOTION COMMANDS

    [MOTION COMAMNDS]: BOOTING UP MOTIONS
 */ 

    // step timer FIRST: safe_trigger() calls stepgen_stop(), and any setup
    // failure below calls safe_trigger()
    if (motion_planner_init() != 0) {
        return 0;
    }

    //axis setup

    if (axis_setup(&x_axis) != 0) {
        return 0;
    }
    if (axis_setup(&y_axis) != 0) {
        return 0;
    }
    if (axis_setup(&z_axis) != 0) {
        return 0;
    }
    //motor power
    if (motor_power() != 0) return 0;  

    //axis enable
    if (axis_enable(&x_axis) != 0) {
        return 0;
    }
    if (axis_enable(&y_axis) != 0) {
        return 0;
    }
    if (axis_enable(&z_axis) != 0) {
        return 0;
    }

    /*
                SCAN: 
                    turns the structured command into target positions (mm -> steps).
                    
                JOG: 
                    this part translates arrow keys --> movement of the motors 

            <EXIT WHEN> all motion commands are clarified --> MOTION PLANNER

            [MOTION PLANNER] 
                SCAN: 
                    takes in the return values from the motion commands are fed into the motion planner. 
                    Uses that info + raster sweep to complete the scans. 
                    FOR MULTIPLE FACES SCAN: calculates the order of the faces that needs to be scanned. 
                    ALSO, coordiantes multi-axis scans 

JOG: 
    simple single axis movement corresponding to the commands given from the app.
    */

    if (serial_conn_init() != 0) {
        printk("ERROR! PC serial not ready\n");
        safe_trigger();
        return 0;
    }

    char cmd[SERIAL_CONN_LINE_MAX];

    while (true) {
        // did the app send us anything?
        if (serial_conn_get_command(cmd, sizeof(cmd))) {
            int result;

            if (is_jog_command(cmd)) {
                result = jog_command(cmd);      // JOG <axis> <dir> <steps>
            } else {
                result = control_command(cmd);  // STOP / PAUSE / CANCEL / SCAN / RESUME (or ERR if unknown)
            }

            serial_conn_reply(result == 0 ? "OK\n" : "ERR\n");
        }
        k_msleep(10);
    }

        /*
            
            <EXIT WHEN> there is a full & complete motion plan for the motors --> MOTION EXECUTOR
                    

            [MOTION EXECUTOR]
                SCAN & JOG: 
                    takes in the return values from the motion planner and actually executes the motion.
                    configures the DRV8462 at startup, sends commands to the zephyr's built in stepper motor api that sends the signals to
                    our motor drivers. 

            <EXIT WHEN> all motion commands are executed --> CASE TASK COMPLETED


        CASE TASK COMPLETED
            we set a time limit (2 minutes) and poll to make sure that we don't get any additional commands from the app. 
        
        <EXIT WHEN> either: 
            1. we get a new command from the app --> CASE TASK
            2. we don't get any new commands from the app after time limit--> CASE STOP MACHINE

        CASE ERROR 
            split into 2 seperate conditions
                CASE CRITICAL
                (e-stop/limit switch/nfault)
                    machine is shut down and the user is notified of the error.
                
                <EXIT WHEN> user does a full reset --> CASE HOMING
                
                CASE NON-CRITICAL
                (radiation)
                    machine is not shut down, but the user is notified of the error.
                
                <EXIT WHEN> problamtic area is rescanned, and is normal --> CASE TASk

        CASE STOP MACHINE
            motor z is lowered down and the power is shut down 
    */


    

/*


    MOTOR MOVEMEBT CODE: 
    while (true) {
        if (gpio_pin_get_dt(&z_axis.nfault) == 1) {   // driver says FAULT
            gpio_pin_toggle_dt(&fw_status_pin);
            k_msleep(100);                            // fast blink = fault
            continue;                                 // skip moving, check again
        }

        axis_move(&z_axis, 1600, 1, 500);  //move 2 rev direciton 1 in 500us steps
        gpio_pin_set_dt(&fw_status_pin, 1); // blink 
        k_msleep(250);
        axis_move(&z_axis, 1600, 0, 500);
        gpio_pin_set_dt(&fw_status_pin, 0); 
        k_msleep(250);

}
}


*/

   
    
}
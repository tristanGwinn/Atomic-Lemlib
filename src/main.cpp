#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "subsystems.h"

// wait until a condition is met
#define WAIT_UNTIL(condition)                                                  \
  do {                                                                         \
    pros::delay(5);                                                            \
  } while (!(condition))


void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    // print position to brain screen
    pros::Task screen_task([&]() {
        while (true) {
            // print robot location to the brain screen
            pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
            pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
            pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
            // delay to save resources
            pros::delay(20);
        }
    });

}

void disabled() {}

void competition_initialize() {}

void autonomous() { }

void arcadeControl(){
    // get left y and right x positions
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);
}

// default op-control code for lemlib
void opcontrol() {
    float lift_pwr = 1.0;
    float claw_pwr = 0.6;
    bool claw_open = false;

    pros::Task toggle_claw_task([&]() {
        while (true) {
            // toggle claw open-closed
            if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                if (claw_open){
                    claw_motor.move(127 * claw_pwr);
                    claw_open = false;
                } else {
                    claw_motor.move(-127);
                    pros::delay(150);
                    claw_motor.move(-127 * 0.15);
                    claw_open = true;
                }
                WAIT_UNTIL(!master.get_digital(pros::E_CONTROLLER_DIGITAL_R2));
            }

            // delay to save resources
            pros::delay(20);
        }
    });

    // loop forever
    while (true) {
        arcadeControl();

        // toggle controls
	    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
            toggle_motor.move(127);
	    } 
	    else {
            toggle_motor.move(0);
	    } 

        // lift controls
	    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
    		lift_motors.move(127 * lift_pwr);
	    }
    	else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
		    lift_motors.move(-127 * lift_pwr);
	    }
        else {
            lift_motors.move(0);
            lift_motors.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
            lift_motors.brake();
        }

        // delay to save resources
        pros::delay(10);
    }
}

#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "subsystems.h"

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

    freeSubsystems();   // make sure the subsystems are free'd!!

    // this wil probably cause memory issues now that i think of it
    // maybe don't use it....

    // update subsystem periodics yay!!
    // pros::Task update_subsystems_task(update_periodics_loop);

}

void disabled() {}

void competition_initialize() {}

// for tuning
void autonomous() {

    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);
    // turn to face heading 90 with a very long timeout
    chassis.turnToHeading(90, 100000);
}


void arcadeControl(){
    // get left y and right x positions
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);
}

// temp control code:
void controls(){

	arcadeControl();

    // claw controls
	if (master.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
        claw.setTargetState(true);
	} 
	else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
        claw.setTargetState(false);
	}

    // claw intake controls
	if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
        claw.setIntakePct(0.75);
	} 
	else {
        claw.setIntakePct(0.0);
	}

    // toggle controls
	if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
        toggle_left.move(1.0 * 127);
        toggle_right.move(1.0 * 127);
	} 
	else {
        toggle_left.move(0);
        toggle_right.move(0);
	}

    // lift controls
	if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
		lift.setPct(0.6);
	}
	else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
		lift.setPct(-0.6);
	} 
    else {
        lift.setPct(0.0);
        lift_motors.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
        lift_motors.brake();
    }
}


// default op-control code for lemlib
void opcontrol() {
    freeSubsystems();

    // loop forever
    while (true) {
		controls();		// run temporary controls (include/controls.h)

        // claw.periodic();
        updateSubsystemPeriodics();     // run subsystem periodics

        // delay to save resources
        pros::delay(10);
    }
}

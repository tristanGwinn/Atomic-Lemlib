#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "subsystems.h"

void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors

    freeSubsystems();   // make sure the subsystems are reset and pretty!!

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

    // this wil probably cause memory issues now that i think of it
    // maybe don't use it....

    // update subsystem periodics yay!!
    // pros::Task update_subsystems_task(update_periodics_loop);
}

void disabled() {}

void competition_initialize() {}

void league_auton_one() {
    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);

    //toggle
    toggle_right.move(0.6 * 127);

    claw.setTargetState(true);
    while (!claw.isAtTarget()) {
        claw.periodic();
        pros::delay(10);
    }
    // freeSubsystems();
    claw.brakeClawMotor(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);

    lift.setPct(1.0 * 127);
    pros::delay(150);
        lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);

    toggle_right.move(0.0);
    chassis.moveToPoint(-15.25, 15.9, 1000, {}, false);

    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, -0.85, 10000, {false, 0, 0.7, 110});

    pros::delay(500);
    claw.setTargetState(false);
    while (!claw.isAtTarget()) {
        claw.periodic();
        pros::delay(10);
    }
    freeSubsystems();
    claw.brakeClawMotor(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);

    chassis.moveToPoint(0, -4.0, 10000, {false, 0, 0.7, 110}, false);
    /*
    chassis.moveToPoint(0, -13.0, 10000, {false, 0, 0.7, 110}, false);

    chassis.setPose(0, 0, 0);

    claw.hold = false;
    claw.setTargetState(true);
    chassis.moveToPoint(15, 18, 1200, {true, 0, 0.3, 95});

    while (!claw.isAtTarget() && chassis.isInMotion()) {
        claw.periodic();
        pros::delay(10);
    }

    claw.hold = true;*/

}

// for tuning
void autonomous() {
    freeSubsystems();

    league_auton_one();
}

void arcadeControl(){
    // get left y and right x positions
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);
}

// control code:
void controls(){
	arcadeControl();

    // claw controls
	if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
        claw.setTargetState(true);
	} else claw.setTargetState(false);
	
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
        lift.removeTarget();
		lift.setPct(0.6);
	}
	else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
        lift.removeTarget();
		lift.setPct(-0.6);
	}
    else {
        if (lift.getTarget() == -1) {
            lift.setPct(0.0);
            lift_motors.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
            lift_motors.brake();
        }
    }

}

// default op-control code for lemlib
void opcontrol() {
    freeSubsystems();

    // loop forever
    while (true) {
		controls();		// run temporary controls (include/controls.h)
        updateSubsystemPeriodics();     // run subsystem periodics

        // delay to save resources
        pros::delay(10);
    }
}

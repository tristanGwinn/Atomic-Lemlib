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
    toggle_left.move(0.6 * 127);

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

/*void skills() {
    // set position to x:0, y:0, heading:0
    chassis.setPose(0, 0, 0);

    toggle_right.move(0.45 * 127);
    toggle_left.move(0.45 * 127);
    
    claw.setTargetState(true);
    while (!claw.isAtTarget()) {
        claw.periodic();
        pros::delay(10);
    }
    // freeSubsystems();
    claw.brakeClawMotor(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    claw.setIntakePct(0.4*127);

    lift.setPct(1.0 * 127);
    pros::delay(300);
        lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);

    toggle_right.move(0.0);
    toggle_left.move(0.0);
    chassis.moveToPoint(15.5, 14.75, 1000, {}, false);

    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 0.85, 10000, {false, 0, 0.7, 110}, false);
    chassis.moveToPoint(0, 0.45, 10000, {false, 0, 0.7, 110}, false);

    lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST);
    claw.brakeIntakeMotor(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
    pros::delay(250);
    claw.setTargetState(false);
    while (!claw.isAtTarget()) {
        claw.periodic();
        pros::delay(10);
    }
    freeSubsystems();

    // go for next pin
    lift.setPct(1.0 * 127);
    pros::delay(200);
        lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST);
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, -17, 1000, {.forwards=false}, false);
    chassis.moveToPoint(-19, -3, 1000, {}, false);
    chassis.moveToPose(-22, 3.5, -50, 1000, {.maxSpeed=30});
    claw.setTargetState(true);
    while (!claw.isAtTarget()) {
        claw.periodic();
        pros::delay(10);
    }
    claw.setIntakePct(0.4*127);
    lift.setPct(1.0 * 127);
    pros::delay(450);
        lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);

    // score it
    chassis.moveToPoint(-4, 6, 1000, {}, false);
    lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_COAST);
    claw.brakeIntakeMotor(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
    pros::delay(100);
    claw.setTargetState(false);
    while (!claw.isAtTarget()) {
        claw.periodic();
        pros::delay(10);
    }
    freeSubsystems();
}*/

void skills() {
    claw.setTargetState(false);
    claw.brakeClawMotor(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
    lift.setPct(0.3*127);
    pros::delay(200);
    lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD); // this is just to get the lift/claw out of the way to not hit anything
    chassis.setPose(-65, 1, 90); // set the starting point of robot on the field

    // first score
    chassis.moveToPoint(-46.767, 0.5, 1000);
    chassis.turnToHeading(180, 1000);
    chassis.moveToPoint(-46.767, -15.324, 1000);

    // go to matchload (1)
    chassis.moveToPoint(-46.767, -3, 600, {.forwards=false}, false);
    chassis.moveToPoint(-58, -5, 1000, {.earlyExitRange=3});
    chassis.moveToPoint(-58, -44.578, 1000);
    chassis.moveToPoint(-53, -58.707, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, -58.707, 1000);

    // score (1)
    chassis.moveToPoint(-55, -58.707, 1000, {.forwards=false});
    chassis.moveToPoint(-48, -32, 1000);
    chassis.turnToHeading(0, 1000);
    chassis.moveToPoint(-50, -29, 1000, {}, false);
    pros::delay(10000); //remove this
    //theoretically every position before this is correct

    // back to matchloader (2)
    chassis.moveToPoint(-55, -58.707, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, -58.707, 1000);

    // score (2)
    chassis.moveToPoint(-55, -58.707, 1000, {.forwards=false});
    chassis.moveToPoint(-46.966, -29, 1000, {}, false);
    pros::delay(1000); //remove this

    // back to matchloader (3)
    chassis.moveToPoint(-55, -58.707, 1000, {.forwards=false});
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, -58.707, 1000);

    // score (3)
    chassis.moveToPoint(-55, -58.707, 1000, {.forwards=false});
    chassis.moveToPoint(-46.966, -29, 1000, {}, false);
    pros::delay(1000); //remove this

    // back to matchloader (4)
    chassis.moveToPoint(-55, -58.707, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, -58.707, 1000);

    // score (4)
    chassis.moveToPoint(-55, -58.707, 1000, {.forwards=false});
    chassis.moveToPoint(-46.966, -29, 1000, {}, false);
    pros::delay(1000); //remove this

    // go to other matchloader (1)
    chassis.moveToPoint(-46.966, -40, 1000, {.forwards=false});
    chassis.moveToPoint(-60, -31, 1000, {.earlyExitRange=3});
    chassis.moveToPoint(-60, 23, 1000, {.earlyExitRange=3});
    chassis.moveToPoint(-52, 58.767, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, 58.767, 1000);

    // score (1)
    chassis.moveToPoint(-55, 58.767, 1000, {.forwards=false});
    chassis.moveToPoint(-46.966, 29,  1000, {}, false);

    // back to matchloader (2)
    chassis.moveToPoint(-46.966, 40, 1000, {.forwards=false});
    chassis.moveToPoint(-52, 58.767, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, 58.767, 1000);

    // score (2)
    chassis.moveToPoint(-55, 58.767, 1000, {.forwards=false});
    chassis.moveToPoint(-46.966, 29,  1000, {}, false);

    // back to matchloader (3)
    chassis.moveToPoint(-46.966, 40, 1000, {.forwards=false});
    chassis.moveToPoint(-52, 58.767, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, 58.767, 1000);

    // score (3)
    chassis.moveToPoint(-55, 58.767, 1000, {.forwards=false});
    chassis.moveToPoint(-46.966, 29,  1000, {}, false);

    // back to matchloader (4)
    chassis.moveToPoint(-46.966, 40, 1000, {.forwards=false});
    chassis.moveToPoint(-52, 58.767, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-62, 58.767, 1000);

    // score (4)
    chassis.moveToPoint(-55, 58.767, 1000, {.forwards=false});
    chassis.moveToPoint(-46.966, 29,  1000, {}, false);

    // park
    chassis.moveToPoint(-46.966, 40, 1000, {.forwards=false});
    chassis.moveToPoint(-5, 5, 1000);
}

// for tuning
void autonomous() {
    freeSubsystems();

    skills();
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
	static bool claw_closed = false;
    if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R2)) {
        claw_closed = !claw_closed;
    }
    claw.setTargetState(claw_closed);
	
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

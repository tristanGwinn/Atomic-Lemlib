#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "pros/llemu.hpp"

#include "subsystems.h"
#include "autons.h"

// wait until a condition is met
#define WAIT_UNTIL(condition) \
    do                        \
    {                         \
        pros::delay(5);       \
    } while (!(condition))


LV_IMAGE_DECLARE(logo);
const bool logoOnBrain = true;

void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    intitalize_subsystem_periodics();

	if (logoOnBrain){
        pros::lcd::shutdown();
		lv_obj_t *img = lv_image_create(lv_screen_active());
		lv_image_set_src(img, &logo);
		lv_obj_align(img, LV_ALIGN_CENTER, 0, 0);
	} 
    else {
        pros::Task screenTask([&]() {
            while (true) {
                // print robot location to the brain screen
                pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
                pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
                pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
                // log position telemetry
                lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
                // delay to save resources
                pros::delay(50);
            }
        });
    }
}

void disabled() {}

void competition_initialize() {}

void autonomous() {
    // common_auto();  // near side
    far_auto();
    // modified_far_auto(); 
    // skills_auto();

    // for testing purposes
    // chassis.waitUntilDone();
    // chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
}

void opArcadeControl() {
    // get left y and right x positions
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);
}

void opLiftControls() {
    // lift controls
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
        lift.setPctVel(1.0);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1))
        lift.setPctVel(-0.7);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        lift.setTarget(0);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT))
        lift.setTarget(0.15);
    else if (!lift.getTarget().has_value())
    {
        lift.setPctVel(0);
        lift.brakeMotors(MOTOR_BRAKE_HOLD);
    }
}

bool wedgeState = false;
bool claw_open = false;

// default op-control code for lemlib
void opcontrol() {
    // remove leftovers from autonomous control
    lift.setPctVel(0);
    lift.removeTarget();

    // claw_motor.set_brake_mode(MOTOR_BRAKE_HOLD);

    // TODO: make this not be a thread / use a cleaner solution
    pros::Task toggle_claw_task([&]() {
        while (true) {
            // toggle claw open-closed
            if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                if (claw_open){
                    claw_motor.move(127 * 0.67);
                    claw_open = false;
                } else {
                    claw_motor.move(-127);
                    pros::delay(150);
                    // claw_motor.brake();
                    claw_motor.move(-127 * 0.15);
                    claw_open = true;
                }
                WAIT_UNTIL(!master.get_digital(pros::E_CONTROLLER_DIGITAL_R2));
            }
            // delay to save resources
            pros::delay(20);
        }  });

    // loop forever
    while (true)
    {
        opArcadeControl();
        opLiftControls();

        // toggle controls
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
            toggle_motor.move(127);
        else
            toggle_motor.move(0);

        // wedges
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B))
        {
            wedgeState = !wedgeState;
            wedge1.set_value(wedgeState);
            wedge2.set_value(wedgeState);
        }

        // delay to save resources
        pros::delay(10);
    }
}

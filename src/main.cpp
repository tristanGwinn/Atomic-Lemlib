#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "pros/llemu.hpp"
#include "subsystems.h"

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
        /*
        pros::Task sceen_task_lift([&]() {
            while (true) {
                // print robot location to the brain screen
                pros::lcd::print(0, "Lift Target Position: %f %", lift.getPosition() * 100);
                pros::lcd::print(0, "Lift Measured Position: %f %", lift.getTarget().value_or(0) * 100);
                pros::lcd::print(0, "Lift Error: %f %", (lift.getPosition() - lift.getTarget().value_or(0)) * 100 / lift.getPosition());
                // delay to save resources
                pros::delay(50);
            }
        });
        */
        pros::Task screenTask([&]() {
            while (true) {
                // print robot location to the brain screen
                pros::lcd::print(0, "X: %f", chassis.getPose().x); // x
                pros::lcd::print(1, "Y: %f", chassis.getPose().y); // y
                pros::lcd::print(2, "Theta: %f", chassis.getPose().theta); // heading
                // print lift data to the brain screen
                /* pros::lcd::print(4, "Lift Target Position: %f %", lift.getPosition() * 100);
                pros::lcd::print(5, "Lift Measured Position: %f %", lift.getTarget().value_or(0) * 100);
                pros::lcd::print(6, "Lift Error: %f %", (lift.getPosition() - lift.getTarget().value_or(0)) * 100 / lift.getPosition()); */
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

///
// TODO: MOVE AUTONOMOUS FUNCTIONS TO A SEPERATE SOURCE FILE
///


// chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);

// far side autonomous routine. begins same as common auton (reflected over y-axis), but changes after toggle flip.
void far_auto() {
    // Intialize
    chassis.setPose(0, 1, 29);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    
    claw_motor.move(127);

    // Score Pin
    lift.setTarget(0.15);
    pros::delay(375);
    lift.setTarget(0);
    pros::delay(430);

    // Get Wall Pin (First) 
    // chassis.turnToPoint(3.2, 5.0, 750);
    chassis.moveToPoint(1.85, 4.15, 750, {.maxSpeed = 70});
    chassis.swingToHeading(0, lemlib::DriveSide::LEFT, 500, {.minSpeed = 127}, false);

    chassis.turnToPoint(-13, -5.15, 750, {.forwards = false, .earlyExitRange = 1.2});
    lift.setTarget(0.27);
    chassis.moveToPoint(-11, -4.0, 750, {.forwards =  false});

    // Score First Pin
    chassis.turnToPoint(1, -5.5, 750, {.earlyExitRange = 1});
    lift.setTarget(0.29);
    chassis.moveToPoint(1, -4.85, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(380);
    claw_motor.move(-127);
    pros::delay(50);

    // Flip Toggle
    chassis.moveToPoint(-11, -3, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.turnToPoint(-12, 10.5, 750, {.forwards = false});
    chassis.moveToPoint(-12, 10.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    /* UNTESTED
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); 
    chassis.tank(-127, -127); pros::delay(20);  // this will help make sure the robot is aligned w/o wheel slip
    chassis.cancelMotion();*/
    lift.setPctVel(-0.6);
    pros::delay(70);
    lift.setTarget(0);
    pros::delay(480);
    chassis.moveToPoint(-12, -1.75, 1000, {.forwards = true});

    // Get Wall Pin (Second)
    chassis.turnToPoint(-29, -0.75, 750);
    claw_motor.move(127);
    chassis.moveToPoint(-25, -0.3, 750, {.minSpeed = 10, .earlyExitRange = 1.5});
    chassis.moveToPoint(-31.75, 0.15, 750, {}, false);
    pros::delay(500);   // wait a lil before grabbing
    chassis.swingToHeading(0, lemlib::DriveSide::RIGHT, 500, {.minSpeed = 127}, false);
    /* UNTESTED
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST); 
    chassis.tank(90, 90); pros::delay(20);  // this will help make sure the robot gets the pin w/o hella wheel slip
    chassis.cancelMotion();*/
    pros::delay(200);   // wait a lil before leaving

    // Score Second Pin
    // chassis.turnToPoint(-13, -3.0, 750, {.forwards = false});
    chassis.turnToHeading(-74, 750);
    lift.setTarget(0.5);
    chassis.moveToPoint(-20, -8.7, 1000, {.forwards = false}); // back out

    chassis.turnToPoint(0, -8.7, 1000);
    chassis.moveToPoint(0, -8.7, 1000, {.minSpeed = 40, .earlyExitRange = 1}, false);  // move to score
    pros::delay(150);
    lift.setPctVel(-0.60);  // drop that ho
    pros::delay(50);
    lift.setTarget(0);
}

// this is the version that we made for elims that we scapped
 /*void far_auto() {
    // Intialize
    chassis.setPose(0, 1, 29);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    
    claw_motor.move(127);

    // Score Pin
    lift.setTarget(0.15);
    pros::delay(375);
    lift.setTarget(0);
    pros::delay(370);

    // Get Wall Pin (First) 
    // chassis.turnToPoint(3.2, 5.0, 750);
    chassis.moveToPoint(1.85, 4.15, 750, {.maxSpeed = 70});
    chassis.swingToHeading(0, lemlib::DriveSide::LEFT, 500, {.minSpeed = 127}, false);

    chassis.turnToPoint(-13, -5.15, 750, {.forwards = false, .earlyExitRange = 1.2});
    lift.setTarget(0.27);
    chassis.moveToPoint(-11, -4.0, 750, {.forwards =  false});

    // Score First Pin
    chassis.turnToPoint(1, -5.5, 750, {.earlyExitRange = 1});
    lift.setTarget(0.29);
    chassis.moveToPoint(1, -5.5, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(380);
    claw_motor.move(-127);
    pros::delay(50);

    // Flip Toggle
    chassis.moveToPoint(-12, -3.2, 850, {.forwards = false});
    lift.setTarget(0.25);
    chassis.turnToHeading(190.0, 350);
    // chassis.turnToPoint(-12, 10.5, 750, {.forwards = false});
    chassis.moveToPoint(-10, 11.2, 1250, {.forwards = false, .minSpeed = 20});
    chassis.waitUntilDone();

    chassis.setPose(chassis.getPose().x, 6, 180);    // this helps to prevent x position winding up from vertical slip
    chassis.tank(-127, -127, true);
    lift.setTarget(0);
    pros::delay(400);
    chassis.cancelMotion();

    // pose reset
    chassis.setPose(chassis.getPose().x, 6, 180);    // square up against the toggle wall
    chassis.moveToPoint(chassis.getPose().x, -11, 1000, {.forwards = true, .minSpeed = 40, .earlyExitRange = 1}, false);
    chassis.setPose(chassis.getPose().x, 6 - (back_dist.get_distance()/25.4) - 3, chassis.getPose().theta); // sneak in a reset (3 is roughly the back distance offset)

    pros::delay(50);   // let the reset not mess up
    // chassis.moveToPoint(20.0, -2.75, 750, {}, false);

    // Get Wall Pin (Second)
    chassis.turnToPoint(-31.6, -0.15, 750);
    claw_motor.move(127);
    chassis.moveToPoint(-30.8, -3.2, 750, {.maxSpeed = 78}, false);
    pros::delay(450);   // wait a lil before grabbing
    chassis.swingToHeading(0, lemlib::DriveSide::RIGHT, 500, {.minSpeed = 127}, false);
    pros::delay(100);   // wait a lil before leaving
    chassis.setPose(-34, 6, chassis.getPose().theta);

    // Score Second Pin
    // chassis.turnToPoint(-10, -16, 750, {.forwards = false});
    chassis.turnToHeading(-80, 600);
    lift.setTarget(0.5);
    chassis.moveToPoint(-18, -14, 1000, {.forwards = false, .minSpeed = 60, .earlyExitRange = 1.5}); // back out

    // chassis.turnToPoint(0, -18, 750, {.minSpeed = 30, .earlyExitRange = 2.2});
    chassis.turnToHeading(90, 600);
    chassis.moveToPoint(1.2, -13, 1100, {.minSpeed = 40, .earlyExitRange = 1}, false);  // move to score
    pros::delay(100);
    chassis.tank(45, 45, true); // paranoia, lowkey
    lift.setPctVel(-0.60);  // drop dat ho
    pros::delay(50);
    lift.setTarget(0);
}*/

// this is a modified version of the regular far side autonomous routine. it scores the final pin of the original on a black goal
void modified_far_auto() {
    // Intialize
    chassis.setPose(0, 1, 29);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    
    claw_motor.move(127);

    // Score Pin
    lift.setTarget(0.15);
    pros::delay(375);
    lift.setTarget(0);
    pros::delay(500);

    // Get Wall Pin (First)
    chassis.turnToPoint(3.0, 5.0, 750);
    chassis.moveToPoint(1.8, 4.25, 750);
    chassis.swingToHeading(0, lemlib::DriveSide::LEFT, 500, {.minSpeed = 127}, false);

    chassis.turnToPoint(-13, -6, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.moveToPoint(-11, -7, 750, {.forwards =  false});

    // Score First Pin
    chassis.turnToPoint(0, -7, 750);
    chassis.moveToPoint(0, -7, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Flip Toggle
    chassis.moveToPoint(-11, -3, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.turnToPoint(-12, 10.5, 750, {.forwards = false});
    chassis.moveToPoint(-12, 10.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    chassis.moveToPoint(-12, -5.0, 1000, {.forwards = true, .minSpeed = 40, .earlyExitRange = 1});

    // Get Wall Pin (Second)
    chassis.turnToPoint(-31.6, -0.75, 750);
    claw_motor.move(127);
    chassis.moveToPoint(-30.7, -0.25, 750, {}, false);
    pros::delay(500);   // wait a lil before grabbing
    chassis.swingToHeading(0, lemlib::DriveSide::RIGHT, 500, {.minSpeed = 127}, false);
    pros::delay(200);   // wait a lil before leaving

    // Score Second Pin (ON BLACK GOAL)
    chassis.turnToPoint(-15, -12, 750, {.forwards = false});
    lift.setTarget(0.5);
    chassis.moveToPoint(-16, -8, 750, {.forwards = false}); // back out

    chassis.turnToPoint(-40, -8, 750);
    chassis.moveToPoint(-40, -8, 1000, {.minSpeed = 40, .earlyExitRange = 1}, false);  // move to score
    pros::delay(200);
    lift.setPctVel(-0.65);  // drop that ho
    lift.setTarget(0);

}

// near side (common) autonomous routine. run before skills function, 3 pins + preload = net 4
void common_auto() {
    // Intialize
    chassis.setPose(0, 1, -29);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    
    claw_motor.move(127);

    // Score Pin
    lift.setTarget(0.15);
    pros::delay(375);
    lift.setTarget(0);
    pros::delay(500);

    // Get Wall Pin (First)
    chassis.turnToPoint(-3.0, 5.0, 750);
    chassis.moveToPoint(-1.8, 4.25, 750);
    chassis.swingToHeading(0, lemlib::DriveSide::RIGHT, 500, {.minSpeed = 127}, false);

    chassis.turnToPoint(13, -4, 750, {.forwards = false});
    lift.setTarget(0.35);
    chassis.moveToPoint(11, -3, 750, {.forwards =  false});

    // Score First Pin
    chassis.turnToPoint(0, -10, 750);
    chassis.moveToPoint(0, -9.2, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Flip Toggle
    chassis.moveToPoint(13, -0.5, 750, {.forwards = false});
    lift.setTarget(0.25);
    // chassis.turnToPoint(16, 11.5, 750, {.forwards = false});
    // chassis.turnToHeading(-150, 600);
    chassis.swingToHeading(-150, lemlib::DriveSide::RIGHT, 650, {.minSpeed = 70});
    chassis.moveToPoint(20, 9.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 1});    // the robot LOVES to drift here!!!
    chassis.waitUntilDone();
    lift.setPctVel(-0.7);
    pros::delay(120);
    lift.setTarget(0);
    pros::delay(220);

    // Second Pin
    chassis.moveToPoint(12.0, -13.5, 750);
    chassis.turnToPoint(0, -27, 750);
    chassis.moveToPoint(-0.25, -30, 750, {.maxSpeed = 80, .minSpeed = 10});
    chassis.waitUntil(8);
    chassis.cancelMotion();
    chassis.moveToPoint(-1.45, -31, 750, {.maxSpeed = 40}, false);
    claw_motor.move(127);
    pros::delay(450);

    // Score Second Pin
    lift.setTarget(0.5);
    chassis.turnToPoint(-3.5, -12, 750, {.maxSpeed = 90});
    //chassis.swingToPoint(-4, -14, lemlib::DriveSide::RIGHT, 750);
    chassis.moveToPoint(-4, -16, 1000, {.maxSpeed = 90, .minSpeed = 20, .earlyExitRange = 1.5});
    chassis.moveToPoint(-4.5, -14, 1000, {.maxSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(425);
    claw_motor.move(-127);

    // Pick Up Third Pin
    chassis.moveToPoint(-2, -21, 1000, {.forwards = false, .maxSpeed = 105, .minSpeed = 30, .earlyExitRange = 1.0});
    chassis.moveToPoint(-12.0, -19.75, 750, {.forwards = false});
    lift.setTarget(0);
    chassis.turnToPoint(-26.5, -11.0, 750);

    chassis.moveToPoint(-30., -7.5, 1000, {.maxSpeed = 105, .minSpeed = 20});
    chassis.waitUntil(5); 
    chassis.cancelMotion();
    chassis.moveToPoint(-30.0, -8.5, 1000, {.maxSpeed = 40});
    chassis.waitUntilDone();

    claw_motor.move(127);
    pros::delay(150);

    // Score Third Pin
    lift.setTarget(0.75);
    chassis.turnToPoint(-8.7, -4.0, 750);
    chassis.moveToPoint(-8.4, -4.0, 1000, {.maxSpeed = 52, .earlyExitRange = 1.5}, false);
    lift.setPctVel(-0.45);
    pros::delay(200);
    lift.setTarget(0);
    pros::delay(120);
}

// skills autonomous routine. this is a continuation of the common (near) autonomous.
void skills_auto() {
    common_auto();
    // chassis.setPose(-9.5,-10,90);    // for testing

    claw_motor.move(-127);  // avoid getting hooked
    pros::delay(100);

    // Go To Matchload (1)
    chassis.moveToPoint(-40.5, -8, 1000, {.forwards = false});
    chassis.turnToHeading(0, 1000, {.minSpeed = 40});   // face the loader
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(10.5, 55, 750, {.maxSpeed = 60}, false);
    pros::delay(500);

    // Go Score
    chassis.moveToPoint(17, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.15);
    chassis.turnToPoint(21, 14, 750);
    chassis.moveToPoint(21, 14, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setPctVel(-0.45);
    pros::delay(100);
    lift.setTarget(0);
    pros::delay(320);
    claw_motor.move(-127);

    // Go To Matchload (2)
    chassis.moveToPoint(7, 30, 750, {.forwards = false});
    chassis.turnToHeading(0, 1000);
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7.5, 54, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(500);

    // Go Score
    chassis.moveToPoint(17, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.35);
    chassis.turnToPoint(21, 14, 750);
    chassis.moveToPoint(20, 11, 1000, {.maxSpeed = 70, .earlyExitRange = 1});
    chassis.waitUntilDone();
    pros::delay(200);
    lift.setPctVel(-0.45);
    pros::delay(200);
    lift.setTarget(0);
    pros::delay(300);
    claw_motor.move(-127);

    // Go To Matchload (3)
    chassis.moveToPoint(7, 30, 750, {.forwards = false});
    chassis.turnToHeading(-1.5, 1000);
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(6, 53.5, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(500);

    // Go Score
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.45);
    chassis.turnToPoint(21, 14, 750);
    chassis.moveToPoint(18.5, 13, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setPctVel(-0.45);
    pros::delay(200);
    lift.setTarget(0);
    pros::delay(200);
    claw_motor.move(-127);
    pros::delay(100);

    // Go To Matchload (4)
    chassis.moveToPoint(7, 30, 750, {.forwards = false});
    chassis.turnToHeading(-2, 1000);
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(6, 56, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(500);

    // Go Score
    chassis.moveToPoint(18.75, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.56);
    chassis.turnToPoint(21, 14, 750);
    chassis.moveToPoint(20, 13, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setPctVel(-0.45);
    pros::delay(200);
    lift.setTarget(0);
    pros::delay(150);
    claw_motor.move(-127);
    pros::delay(100);

    // Go To Matchload (5)
    chassis.moveToPoint(10, 30, 750, {.forwards = false});
    chassis.turnToHeading(-2.5, 1000);
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(5.9, 54, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(500);

    // Go Score
    chassis.moveToPoint(19.2, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.75);
    chassis.turnToPoint(21, 14, 750);
    chassis.moveToPoint(20, 13, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setPctVel(-0.45);
    pros::delay(200);
    lift.setTarget(0);
    pros::delay(75);
    claw_motor.move(-127);
    pros::delay(120);

    // Go To Matchload (6)
    chassis.moveToPoint(7, 30, 750, {.forwards = false});
    chassis.turnToHeading(0, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(4, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone();
    pros::delay(500);

    // Go Flip The Toggle
    chassis.moveToPoint(11.0, 20, 1200, {.forwards = false});
    chassis.moveToPoint(10.5, -10, 1200, {.forwards = false});
    lift.setTarget(0.15);
    // chassis.moveToPoint(10, -12, 1200, {.forwards = true});
    chassis.turnToHeading(90, 1000);
    claw_motor.move(95);
    chassis.moveToPoint(-8, -7.5, 1200, {.forwards = false}, false);
    lift.setTarget(0);
    pros::delay(350);

    // Go score in center goal (AVOIDING THE RED CUP & PIN)
    chassis.moveToPoint(30, -10, 1200, {.minSpeed = 30, .earlyExitRange = 1.5});
    chassis.moveToPoint(40, -8, 1200, {.minSpeed = 15, .earlyExitRange = 1});
    chassis.moveToPoint(51.5, -5, 1200, {.earlyExitRange = 1});
    lift.setTarget(0.5);
    // chassis.swingToHeading(35, lemlib::DriveSide::LEFT, 1000, {.minSpeed = 40, .earlyExitRange = 1.5});
    // chassis.moveToPoint(58, 2, 1200, {.minSpeed = 50, .earlyExitRange = 1});
    chassis.moveToPoint(58, -2.2 , 1200, {.maxSpeed = 60, .minSpeed = 10, .earlyExitRange = 1.5});
    lift.setTarget(0.6);
    // chassis.swingToHeading(90, lemlib::DriveSide::LEFT, 1000, {.maxSpeed = 80, .earlyExitRange = 1});
    chassis.moveToPoint(72, 4, 1200,  {.maxSpeed = 60});
    // chassis.moveToPoint(70, 2, 400,  {.forwards = false, .maxSpeed = 30}, false);
    pros::delay(200);
    lift.setTarget(0.21);  // drop that ho
    pros::delay(700);
    claw_motor.move(25);
    pros::delay(550);
    lift.removeTarget();  // give her a break
    claw_motor.move(0);


}

void autonomous() {
    // common_auto();  // near side
    far_auto();
    // modified_far_auto(); 
    // skills_auto();

    // for testing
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

// float lift_pwr = 1.0;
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

void liftDemo() {
    WAIT_UNTIL(master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT));
    lift.setTarget(0.50);
    WAIT_UNTIL(!master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT));
    WAIT_UNTIL(master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT));
    lift.setTarget(0.15);    // so that we dont slam on the table
    WAIT_UNTIL(!master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT));
    WAIT_UNTIL(master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT));
    return;
}

float claw_pwr = 0.6;

bool wedgeState = false;
bool claw_open = false;

// default op-control code for lemlib
void opcontrol() {
    // To run skills in driver... (if desired)
    /*WAIT_UNTIL(master.get_digital(pros::E_CONTROLLER_DIGITAL_A));
    skills_auto();*/ 

    // remove leftovers from autonomous control
    lift.setPctVel(0);
    lift.removeTarget();

    // lift demonstration code, press right to cycle
    // liftDemo();

    // claw_motor.set_brake_mode(MOTOR_BRAKE_HOLD);

    // TODO: make this not be a thread / use a cleaner solution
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

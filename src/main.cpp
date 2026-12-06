#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "subsystems.h"

// wait until a condition is met
#define WAIT_UNTIL(condition) \
    do                        \
    {                         \
        pros::delay(5);       \
    } while (!(condition))


void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    intitalize_subsystem_periodics();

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

void disabled() {}

void competition_initialize() {}

// far side autonomous routine. begins same as common auton (reflected over y-axis), but changes after toggle flip.
void far_auto(){
    // Intialize
    chassis.setPose(0, 0, 29);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    
    claw_motor.move(127);

    // Score Pin
    lift.setTarget(0.15);
    pros::delay(375);
    lift.setTarget(0);
    pros::delay(500);

    // Get Wall Pin (First)
    chassis.moveToPoint(1.75, 6, 750);
    chassis.swingToHeading(0, lemlib::DriveSide::LEFT, 500, {.minSpeed = 127});

    chassis.turnToPoint(-13, -6, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.moveToPoint(-11, -7, 750, {.forwards =  false});

    // Score First Pin
    chassis.turnToPoint(0, -9, 750);
    chassis.moveToPoint(0, -8.8, 1000, {.minSpeed = 40, .earlyExitRange = 1});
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

    chassis.moveToPoint(-12, 2.0, 1000, {.forwards = true, .minSpeed = 40, .earlyExitRange = 1});

    // Get Wall Pin (Second)
    chassis.turnToPoint(-40.0, 7.0, 750);
    chassis.moveToPoint(-40.0, 7.0, 750);
    chassis.swingToHeading(0, lemlib::DriveSide::RIGHT, 500, {.minSpeed = 127}, false);

    // Score Second Pin
    chassis.turnToPoint(-13, -8, 750, {.forwards = false});
    lift.setTarget(0.5);
    chassis.moveToPoint(-13, -8, 750, {.forwards = false}); // back out

    chassis.turnToPoint(0, -9, 750);
    chassis.moveToPoint(0, -8.8, 1000, {.minSpeed = 40, .earlyExitRange = 1}, false);  // move to score
    lift.setPctVel(-1.0);  // drop that ho
    pros::delay(150);
    lift.setTarget(0);

}

// near side (common) autonomous routine. run before skills function, 3 pins + preload = net 4
void common_auto(){
    // Intialize
    chassis.setPose(0,0,-29);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    
    claw_motor.move(127);

    // Score Pin
    lift.setTarget(0.15);
    pros::delay(375);
    lift.setTarget(0);
    pros::delay(500);

    // Get Wall Pin
    chassis.moveToPoint(-1, 6, 750);
    chassis.swingToHeading(0, lemlib::DriveSide::RIGHT, 500, {.minSpeed = 127});

    chassis.turnToPoint(13, -6, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.moveToPoint(11, -7, 750, {.forwards =  false});

    // Score First Pin
    chassis.turnToPoint(0, -9, 750);
    chassis.moveToPoint(0, -8.8, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Flip Toggle
    chassis.moveToPoint(11, -3, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.turnToPoint(15, 10.5, 750, {.forwards = false});
    chassis.moveToPoint(15, 10.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);

    // Second Pin
    chassis.moveToPoint(12.0, -13.5, 750);
    chassis.turnToPoint(4.8, -28.2, 750);
    chassis.moveToPoint(4.8, -28.2, 750, {.maxSpeed = 100}); //
    chassis.waitUntilDone();
    claw_motor.move(127);
    pros::delay(250);

    // Score Second Pin
    lift.setTarget(0.5);
    chassis.turnToPoint(-1, -12, 750);
    //chassis.swingToPoint(-4, -14, lemlib::DriveSide::RIGHT, 750);
    chassis.moveToPoint(-1, -13, 1000, {.maxSpeed = 50, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Pick Up Third Pin
    chassis.moveToPoint(-12.0, -19.75, 750, {.forwards = false});
    lift.setTarget(0);
    chassis.turnToPoint(-26.5, -11.0, 750);
    chassis.moveToPoint(-26.5, -11.0, 1000, {.maxSpeed = 100});
    chassis.waitUntilDone();
    claw_motor.move(127);
    pros::delay(250);

    // Score Third Pin
    lift.setTarget(0.75);
    chassis.turnToPoint(-8.7, -4.0, 750);
    chassis.moveToPoint(-8.7, -4.0, 1000, {.maxSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setPctVel(-0.7);
    pros::delay(300);
    claw_motor.move(-127);
    lift.setTarget(0);
}

// skills autonomous routine. this is a continuation of the common (near) autonomous.
void skills_auto(){
    common_auto();
    // chassis.setPose(-9.5,-10,90);    // for testing

    // Go To Matchload (6)
    chassis.moveToPoint(-42, -8, 1000, {.forwards = false});
    chassis.turnToHeading(0, 1000, {.minSpeed = 40});   // face the loader
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(250);

    // Go Score
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    lift.setTarget(0.15);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Go To Matchload (6)
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::delay(250);

    // Go Score
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.25);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1000, {.earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Go To Matchload (6)
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone();
    pros::delay(250);

    // Go Score
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.5);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1000, {.maxSpeed = 80, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Go To Matchload (6)
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone();
    pros::delay(250);

    // Go Score
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.75);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1250, {.maxSpeed = 70, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Go To Matchload (6)
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone(); 
    pros::delay(250); 

    // Go Score  
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::delay(250);
    lift.setTarget(0.9);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1250, {.maxSpeed = 60, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::delay(500);
    claw_motor.move(-127);

    // Go To Matchload (6)
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone(); 
    pros::delay(250); 

    // Go Flip The Toggle
    chassis.moveToPoint(7, 0, 1200, {.forwards = false});

}

void autonomous()
{
    // common_auto();
    // far_auto();
    // skills_auto();

    // for testing
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

}

void opArcadeControl()
{
    // get left y and right x positions
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);
}

void opLiftControls(){
    // lift controls
    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
        lift.setPctVel(lift_pwr);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1))
        lift.setPctVel(-lift_pwr);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
        lift.setTarget(0);
    else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT))
        lift.setTarget(0.2);
    else if (!lift.getTarget().has_value() || lift.isInTolerance())
    {
        lift.setPctVel(0);
        lift.brakeMotors(MOTOR_BRAKE_BRAKE);
    }
}

// for tuning teleop control stuff
float lift_pwr = 1.0;
float claw_pwr = 0.6;

bool wedgeState = false;
bool claw_open = false;

// default op-control code for lemlib
void opcontrol()
{
    // remove leftovers from autonomous control
    lift.removeTarget();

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

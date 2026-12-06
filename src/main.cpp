#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "lemlib/chassis/chassis.hpp"
#include "pros/motors.h"
#include "pros/rtos.h"
#include "subsystems.h"

// Tuning flag
bool pidTuning = false;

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
    pros::c::delay(375);
    lift.setTarget(0);
    pros::c::delay(500);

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
    pros::c::delay(500);
    claw_motor.move(-127);

    // Flip Toggle
    chassis.moveToPoint(-11, -3, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.turnToPoint(-12, 10.5, 750, {.forwards = false});
    chassis.moveToPoint(-12, 10.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);

    chassis.moveToPoint(-15, 0.0, 1000, {.forwards = true, .minSpeed = 40, .earlyExitRange = 1});

    // Get Wall Pin (Second)
    chassis.turnToPoint(-42, 9, 750);
    chassis.moveToPoint(-42, 9, 750);

    chassis.swingToHeading(0, lemlib::DriveSide::RIGHT, 500, {.minSpeed = 127});

    // Score Second Pin

}

// near side (common) autonomous routine. run before skills function, 3 pins + preload = net 4
void common_auto(){
    // Intialize
    chassis.setPose(0,0,-29);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD);
    
    claw_motor.move(127);

    // Score Pin
    lift.setTarget(0.15);
    pros::c::delay(375);
    lift.setTarget(0);
    pros::c::delay(500);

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
    pros::c::delay(500);
    claw_motor.move(-127);

    // Flip Toggle
    chassis.moveToPoint(11, -3, 750, {.forwards = false});
    lift.setTarget(0.25);
    chassis.turnToPoint(15, 10.5, 750, {.forwards = false});
    chassis.moveToPoint(15, 10.5, 1000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);

    // Secnd Pin
    chassis.moveToPoint(12.0, -13.5, 750);
    chassis.turnToPoint(4.8, -28.2, 750);
    chassis.moveToPoint(4.8, -28.2, 750, {.maxSpeed = 100}); //
    chassis.waitUntilDone();
    claw_motor.move(127);
    pros::c::delay(250);

    // Score Second Pin
    lift.setTarget(0.5);
    chassis.turnToPoint(-1, -12, 750);
    //chassis.swingToPoint(-4, -14, lemlib::DriveSide::RIGHT, 750);
    chassis.moveToPoint(-1, -13, 1000, {.maxSpeed = 50, .earlyExitRange = 1.5});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);
    claw_motor.move(-127);

    // Pick Up Third Pin
    chassis.moveToPoint(-12.0, -19.75, 750, {.forwards = false});
    lift.setTarget(0);
    chassis.turnToPoint(-26.5, -11.0, 750);
    chassis.moveToPoint(-26.5, -11.0, 1000, {.maxSpeed = 100});
    chassis.waitUntilDone();
    claw_motor.move(127);
    pros::c::delay(250);

    // Score Third Pin
    lift.setTarget(0.75);
    chassis.turnToPoint(-8.7, -4.0, 750);
    chassis.moveToPoint(-8.7, -4.0, 1000, {.maxSpeed = 50, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setPctVel(-0.7);
    pros::c::delay(300);
    claw_motor.move(-127);
    lift.setTarget(0);

}

// skills autonomous routine. this is a continuation of the common (near) autonomous.
void skills_auto(){
    common_auto();
    // chassis.setPose(-9.5,-10,90);    // for testing

    // Go To Matchload
    chassis.moveToPoint(-42, -8, 1000, {.forwards = false});
    chassis.turnToHeading(0, 1000, {.minSpeed = 40});
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::c::delay(250);
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    lift.setTarget(0.15);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1000, {.minSpeed = 40, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);
    claw_motor.move(-127);

    //Matchload 2
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    claw_motor.move(127);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    chassis.waitUntilDone();
    pros::c::delay(250);
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::c::delay(250);
    lift.setTarget(0.25);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1000, {.earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);
    claw_motor.move(-127);


    //Matchload 3
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone();
    pros::c::delay(250);
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::c::delay(250);
    lift.setTarget(0.5);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1000, {.maxSpeed = 80, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);
    claw_motor.move(-127);
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);

    //Matchload 4
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone();
    pros::c::delay(250);
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::c::delay(250);
    lift.setTarget(0.75);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1250, {.maxSpeed = 70, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);
    claw_motor.move(-127);
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);


    //Matchload 5
    chassis.moveToPoint(6, 30, 750, {.forwards = false});
    chassis.turnToHeading(-5, 1000);
    chassis.waitUntilDone();
    chassis.setPose((left_dist.get_distance()/25.4), 58- (front_dist.get_distance()/25.4), chassis.getPose().theta);
    chassis.moveToPoint(7, 53, 750, {.maxSpeed = 60});
    claw_motor.move(127);
    chassis.waitUntilDone();
    pros::c::delay(250);
    chassis.moveToPoint(18, 39, 750, {.forwards = false});
    pros::c::delay(250);
    lift.setTarget(0.9);
    chassis.turnToPoint(24, 14, 750);
    chassis.moveToPoint(24, 14, 1250, {.maxSpeed = 60, .earlyExitRange = 1});
    chassis.waitUntilDone();
    lift.setTarget(0);
    pros::c::delay(500);
    claw_motor.move(-127);

}

void autonomous()
{
    // common_auto();
    far_auto();
    // skills_auto();

    // for testing
    chassis.waitUntilDone();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);



    // I think the stuff below this point is mostly just junk...

    // Get Wall Pin

    /*
    chassis.setPose(0, 0, 0);
    claw_motor.move(127);

    chassis.moveToPoint(0, 6, 2000);
    chassis.swingToHeading(50,DriveSide::RIGHT, 500);
    chassis.swingToHeading(-45,DriveSide::RIGHT, 500, { .maxSpeed = 70});
    //lift_motors.move(100);
    chassis.moveToPoint(10,-2, 1000, {.forwards=false, .earlyExitRange = 3});

    /*
    pros::Task liftTask([]{
        lift_motors.move(127);
        pros::delay(1000);
        lift_motors.move(0);
        lift_motors.brake();
    });
    */
    /*
        chassis.turnToHeading(-105, 500);
        lift_motors.move(100);
        chassis.moveToPoint(-13, -6, 700,{.maxSpeed = 70});
        pros::delay(200);
        lift_motors.move(-127);
        pros::delay(100);
       // lift_motors.move(-120);
        //claw_motor.brake();
        //pros::delay(700);
        claw_motor.move(-127);
        lift_motors.move(0);
        lift_motors.brake();
        claw_motor.move(-127 * 0.15);
        pros::delay(67);
        lift_motors.move(100);
        //pros::delay(100);
        //chassis.moveToPoint(20, -10, 1000,{.forwards=false});
        chassis.moveToPoint(20, -00, 3000, {.forwards = false});
        lift_motors.move(100);
        pros::delay(200);
        chassis.turnToHeading(225, 3000, { .minSpeed = 60});
        lift_motors.move(-127);
        pros::delay(100);
       // lift_motors.move(-120);
        //claw_motor.brake();
        //pros::delay(700);
        claw_motor.move(-127);
        lift_motors.move(0);
        lift_motors.brake();
        chassis.setPose(0,0,0);
        chassis.swingToHeading(90,DriveSide::RIGHT,3000);
        chassis.moveToPoint(48,-5,3000);
        chassis.turnToHeading(0,3000);
    

    // chassis.setPose(0, 0, 0);
    // chassis.moveToPose(0, 0, 0, 2000, {.forwards = false, , .minSpeed = 60, .maxSpeed = 100, exitRange = 2});
    // chassis.arcade(100, 0); //drives forward 100/127 volts
    // exit ranges is how soon a line can exit so for drives its inches and turns its degrees
    // so id suggest 2 on average for drives and 10 on average for turns
    // exit range and .minspeed = 60 is how to motion chain
    chassis.setPose(-18, 60, -30);
    claw_motor.move(127);

    // chassis.moveToPoint(-24, 60, 2000, {.maxSpeed = 70});
    // drive to wall stack
    //  chassis.swingToHeading(0, DriveSide::RIGHT, 800);
    //  chassis.waitUntilDone();    
    lift.setTarget(0.3);
    //   chassis.turnToHeading(-60, 3000);
    
    chassis.moveToPoint(-2, 51, 2000, {.forwards = false, .maxSpeed = 70});
    // drive to turn to goal
    chassis.turnToHeading(-90, 3000);
    chassis.waitUntilDone();
    // (error in mm) * cos( theta * )
    chassis.setPose(chassis.getPose().x, 70.5 - right_dist.get() * 0.0393701 - 4.5, chassis.getPose().theta);

    chassis.moveToPoint(-18, 48, 2000, {.minSpeed = 60});
    // drive to goal
    pros::delay(800);
    lift.setTarget(0.1);
    pros::delay(200);
    claw_motor.move(-127);
    pros::delay(200);
    // chassis.moveToPose(-12, 67, 180, 2000, {.forwards = false,});
    chassis.moveToPoint(-5, 48, 2000, {.forwards = false});
    lift.setTarget(0.2);
    // drive to turn to toggle
    pros::Task liftTask2([]
                         {
                             // lift_motors.move(127);
                             // pros::delay(700);
                             // claw_motor.brake();
                             // lift_motors.brake();
                         });
    chassis.turnToHeading(180, 3000);
    chassis.waitUntilDone();
    chassis.setPose(chassis.getPose().x, 70.5 - back_dist.get() * 0.0393701 - 2, chassis.getPose().theta);
    chassis.moveToPoint(0, 67, 2000, {.forwards = false, .minSpeed = 60});
    // drive to toggle
    pros::delay(350);
    lift.setTarget(0.11);
    // lift_motors.move(-127);
    pros::delay(700);
    // lift_motors.brake();
    chassis.moveToPoint(-5, 61, 2000);
    lift.setTarget(0.05);
    // drive off toggle
    chassis.turnToHeading(90, 3000);
    chassis.waitUntilDone();
    chassis.setPose(-((70.5 - back_dist.get() * 0.0393701) - 2), 70.5 - left_dist.get() * 0.0393701 - 4.5, chassis.getPose().theta);
    chassis.moveToPoint(-47, 56, 2000, {.forwards = false, .minSpeed = 50, .earlyExitRange = 8});
    lift.setTarget(0.0);
    claw_motor.move(-127);
    chassis.waitUntilDone();
    chassis.turnToHeading(90, 800);
    chassis.waitUntilDone();
     chassis.setPose(-((70.5 - back_dist.get() * 0.0393701) - 2), 70.5 - left_dist.get() * 0.0393701 - 4.5, chassis.getPose().theta);
    chassis.moveToPoint(-53, 50, 2000, {.forwards = false});
    // both are driving to turn to matchloader
    chassis.swingToHeading(0, DriveSide::RIGHT, 3000, {.minSpeed = 70, .earlyExitRange = 25});
    // turn to matchloader
    chassis.moveToPoint(-55, 59, 2000);
    wedge1.set_value(true);
    wedge2.set_value(true);
    claw_motor.move(127);
    // drive into matchloader

    chassis.waitUntilDone();
    chassis.setPose(-((70.5 - left_dist.get() * 0.0393701) - 3), 70.5 - front_dist.get() * 0.0393701 - 4, chassis.getPose().theta);
    lift.setTarget(0.01);
    chassis.moveToPoint(-61, 50, 2000, {.forwards = false, .maxSpeed = 60, .earlyExitRange = 4});
    wedge1.set_value(false);
    wedge2.set_value(false);
    chassis.moveToPoint(-63, 41, 2000, {.forwards = false, .maxSpeed = 60});
    // drive to turn to goal (2)
    lift.setTarget(0.15);
    chassis.turnToHeading(120, 3000, {.minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPoint(-54, 29, 2000, {.minSpeed = 60});
    // drive to goal (2)
    pros::delay(800);
    lift.setTarget(0.03);
    pros::delay(300);
    claw_motor.move(-127);
    pros::delay(300);
    
    chassis.moveToPoint(-67, 45, 2000,{.forwards = false, .minSpeed = 70, .earlyExitRange = 8});
    //drive to trun to standing stack 1
    chassis.turnToHeading(90, 2000);
    chassis.waitUntilDone();
    chassis.setPose(-((70.5-back_dist.get()*0.0393701) -2),  66.5 - left_dist.get()* 0.0393701 - 3, chassis.getPose().theta);
    chassis.turnToHeading(67,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    lift.setTarget(0.0);
    chassis.moveToPoint(-57, 44, 2000);
    //drive to standing stack 1
    pros::delay(800);
    claw_motor.move(127);
    chassis.turnToHeading(155,3000);
    lift.setTarget(0.3);
    chassis.moveToPoint(-48, 24, 2000, {.maxSpeed = 70});
    //drive to goal (3)
    pros::delay(600);
    lift.setTarget(0.1);
    pros::delay(200);
    claw_motor.move(-127);
    pros::delay(200);

    chassis.moveToPoint(-48, 48, 2000, {.forwards = false, .minSpeed = 70, .earlyExitRange = 8});
    //drive to turn to stack 2
    chassis.turnToHeading(145,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPoint(-32, 28, 2000,{ .minSpeed = 70, .earlyExitRange = 6});
    //drive to stack 2
    pros::delay(800);
    claw_motor.move(127);
    chassis.turnToHeading(-90,3000);
    lift.setTarget(0.5);
    chassis.moveToPoint(-46, 24, 2000,{.minSpeed = 60 });
    pros::delay(800);
    lift.setTarget(0.3);
    claw_motor.move(-127);
    lift.setTarget(0.5);
    //drive to goal (4)
    /*
    pros::delay(800);
    claw_motor.move(-127);
    chassis.moveToPoint(-28, 24, 2000, {.forwards = false, .minSpeed = 70, .earlyExitRange = 8});
    //drive to turn to matchloader (2)
    chassis.turnToHeading(135,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPoint(-60, 54, 2000,{ .minSpeed = 70, .earlyExitRange = 6});
    //drive to turn matchloader (2)
    pros::delay(800);
    claw_motor.move(-127);
    chassis.turnToHeading(0,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPoint(-58, 60, 2000);
    //drive into matchloader (2)
    chassis.waitUntilDone();
    chassis.setPose((-(70.5-left_dist.get()*0.0393701))-3, 70.5-front_dist.get()*0.0393701-4, chassis.getPose().theta);
    chassis.moveToPoint(-60, 48, 2000, {.forwards = false, .maxSpeed = 60, .earlyExitRange = 8});
    //drive to turn to goal (5)
    chassis.turnToHeading(150,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPose(-48, 32, 180, 2000,{.horizontalDrift = 2, .lead = 0.45, .minSpeed = 60 });
    pros::delay(800);
    claw_motor.move(-127);
    //drive to goal (5)

    pros::delay(800);
    claw_motor.move(-127);
    chassis.moveToPoint(-61, 32, 2000, {.forwards = false, .maxSpeed = 60, .earlyExitRange = 8});
    //drive to turn to wall pin (2)
    chassis.swingToHeading(-90,DriveSide::RIGHT,3000);
    //swings to wall pin (2)
    chassis.turnToHeading(-135,3000,{ .maxSpeed = 70});
    chassis.moveToPoint(-48, 42, 2000, {.forwards = false, .maxSpeed = 60, .earlyExitRange = 8});
    //drive to turn to goal (6)
    chassis.turnToHeading(-180,3000,{ .maxSpeed = 70});
    chassis.waitUntilDone();
    chassis.setPose(-(70.5-right_dist.get()*0.0393701-4.5), chassis.getPose().y, chassis.getPose().theta);
    chassis.moveToPose(-48, 32, 180, 2000,{.horizontalDrift = 2, .lead = 0.45, .minSpeed = 60});
    pros::delay(800);
    claw_motor.move(-127);
    //drive to goal (6)
    */
   
}

/*
 * CONTROLS
 *   UP / DOWN    : increase / decrease the selected gain by the current step
 *   RIGHT / LEFT : make the step bigger / smaller
 *   A            : switch between kP and kD
 *   B            : switch between LATERAL and ANGULAR controller
 *   X            : run test motion (lateral: 24" forward, angular: turn to 90 deg)
 *   Y            : cancel the motion and reset pose to (0, 0, 0)
 *
 * ANGULAR: P: 4.1, D: 27 (D was 25, make it 27-28 for good measure)
 * LATERAL: P: 15, D:
 */

void arcadeControl()
{
    // get left y and right x positions
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);
}

bool wedgeState = false;
// default op-control code for lemlib
void opcontrol()
{
    // for tuning teleop control stuff
    float lift_pwr = 1.0;
    float claw_pwr = 0.6;

    bool claw_open = false;

    // TODO: make this not be a thread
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

    // remove leftovers from autonomous control
    lift.removeTarget();

    // loop forever
    while (true)
    {
        arcadeControl();

        // toggle controls
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2))
            toggle_motor.move(127);
        else
            toggle_motor.move(0);

        // lift controls
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1))
            lift.setPctVel(lift_pwr); // lift_motors.move(127 * lift_pwr);
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1))
            lift.setPctVel(-lift_pwr); // lift_motors.move(-127 * lift_pwr);
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))
            lift.setTarget(0);
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT))
            lift.setTarget(0.2);
        else if (!lift.getTarget().has_value() || lift.isInTolerance())
        {
            lift.setPctVel(0);
            lift.brakeMotors(MOTOR_BRAKE_BRAKE);
        }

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

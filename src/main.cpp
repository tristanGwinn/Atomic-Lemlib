#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "subsystems.h"

// Tuning flag
bool pidTuning = false;

// wait until a condition is met
#define WAIT_UNTIL(condition)                                                  \
  do {                                                                         \
    pros::delay(5);                                                            \
  } while (!(condition))


void initialize() {
    pros::lcd::initialize(); // initialize brain screen
    chassis.calibrate(); // calibrate sensors
    master.clear();

    intitalize_subsystem_periodics();

    pros::Task screen_task([&]() {
        while (true) {
            pros::lcd::print(0, "position: %f", lift.getPosition());
            pros::delay(20);
        }
    });

  /*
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
     */
}

void disabled() {}

void competition_initialize() {}

void autonomous() { 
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
*/

    // chassis.setPose(0, 0, 0);  
    //chassis.moveToPose(0, 0, 0, 2000, {.forwards = false, , .minSpeed = 60, .maxSpeed = 100, exitRange = 2});
    //chassis.arcade(100, 0); //drives forward 100/127 volts
    // exit ranges is how soon a line can exit so for drives its inches and turns its degrees
    //so id suggest 2 on average for drives and 10 on average for turns
    // exit range and .minspeed = 60 is how to motion chain
    chassis.setPose(-18, 60, -30);
    claw_motor.move(127);

    
    chassis.moveToPoint(-24, 70, 2000);
    //drive to wall stack
    chassis.turnToHeading(-75,3000);
    lift.setTarget(0.3);
    chassis.moveToPoint(-8, 52, 2000, {.forwards = false});
    //drive to turn to goal
    chassis.turnToHeading(-90,3000);
    chassis.waitUntilDone();
                  // (error in mm) * cos( theta * )
    chassis.setPose(chassis.getPose().x,70.5-right_dist.get()*0.0393701-4.5,chassis.getPose().theta);
    
    chassis.moveToPoint(-18,48,2000, { .minSpeed = 60});
    //drive to goal
    pros::delay(600);
    lift.setTarget(0.1);
    pros::delay(200);
    claw_motor.move(-127);
    pros::delay(200);
    //chassis.moveToPose(-12, 67, 180, 2000, {.forwards = false,});
    chassis.moveToPoint(-5, 48, 2000, {.forwards = false});
    lift.setTarget(0.2);
    //drive to turn to toggle
    pros::Task liftTask2([]{
        //lift_motors.move(127);
        //pros::delay(700);
       // claw_motor.brake();
       // lift_motors.brake();
    });
    chassis.turnToHeading(180,3000);
    chassis.waitUntilDone();
    chassis.setPose(chassis.getPose().x,70.5-back_dist.get()*0.0393701-2,chassis.getPose().theta);
    chassis.moveToPoint(0, 67,2000, {.forwards = false, .minSpeed = 60});
    //drive to toggle
    pros::delay(350);
    lift.setTarget(0.13);
    //lift_motors.move(-127);
    pros::delay(700);
    //lift_motors.brake();
    chassis.moveToPoint(-5, 63, 2000);
    //drive off toggle
    chassis.turnToHeading(90,3000);
    chassis.waitUntilDone();
    chassis.setPose(chassis.getPose().x,70.5-left_dist.get()*0.0393701-4.5, chassis.getPose().theta);
    chassis.moveToPoint(-42, 55, 2000,{.forwards = false, .minSpeed = 50, .earlyExitRange = 8});
    lift.setTarget(0.0);
    chassis.moveToPoint(-58, 52, 2000,{.forwards = false});
    //both are driving to turn to matchloader
    claw_motor.move(127);
    chassis.swingToHeading(0,DriveSide::RIGHT,3000,{ .minSpeed = 50, .earlyExitRange = 25});
    //turn to matchloader
    wedge1.set_value(true);
    wedge2.set_value(true);
    chassis.moveToPoint(-58, 59, 2000);
    //drive into matchloader
    
    chassis.waitUntilDone();
    chassis.setPose((-(70.5-left_dist.get()*0.0393701))-3, 70.5-front_dist.get()*0.0393701-4, chassis.getPose().theta);
    lift.setTarget(0.01);
    chassis.moveToPoint(-60, 48, 2000, {.forwards = false, .maxSpeed = 60});
    //drive to turn to goal (2)
    lift.setTarget(0.1);
    chassis.turnToHeading(150,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPoint(-60, 32, 2000,{ .minSpeed = 60 });
    //drive to goal (2)
    pros::delay(800);
    claw_motor.move(-127);
    /*
    chassis.moveToPoint(-60, 48, 2000,{.forwards = false, .minSpeed = 70, .earlyExitRange = 8});
    //drive to trun to standing stack 1
    chassis.turnToHeading(90,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPoint(-52, 48, 2000,{ .minSpeed = 70, .earlyExitRange = 6});
    //drive to standing stack 1
    pros::delay(800);
    claw_motor.move(127);
    chassis.turnToHeading(165,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    pros::Task liftTask4([]{
       // lift_motors.move(127);
       // pros::delay(500);
       // lift_motors.move(0);
        //lift_motors.brake();
    });
    chassis.moveToPose(-48, 32, 180, 2000,{.horizontalDrift = 2, .lead = 0.45, .minSpeed = 60 });
    //drive to goal (3)
    pros::delay(800);
    claw_motor.move(-127);
    chassis.moveToPoint(-48, 48, 2000, {.forwards = false, .minSpeed = 70, .earlyExitRange = 8});
    //drive to turn to stack 2
    chassis.turnToHeading(135,3000,{ .minSpeed = 70, .earlyExitRange = 25});
    chassis.moveToPoint(-27, 27, 2000,{ .minSpeed = 70, .earlyExitRange = 6});
    //drive to stack 2
    pros::delay(800);
    claw_motor.move(127);
    chassis.turnToHeading(-90,3000);
    chassis.moveToPose(-40, 24, 90, 2000,{.horizontalDrift = 2, .lead = 0.45, .minSpeed = 60 });
    pros::delay(800);
    claw_motor.move(-127);
    //drive to goal (4)
    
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


void arcadeControl(){
    // get left y and right x positions
    int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
    int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

    // move the robot
    chassis.arcade(leftY, rightX);
}

// STRAIGHT VIBE CODED SLOP

namespace tuner {

enum class Target { LATERAL, ANGULAR };
enum class Gain { KP, KD };

struct Gains {
    float kP = 5;
    float kI = 0;
    float kD = 0;
    float windup = 0;
};

Gains lateral;
Gains angular;

constexpr float STEPS[] = {0.01f, 0.1f, 0.5f, 1.0f, 5.0f, 10.0f};
constexpr int NUM_STEPS = sizeof(STEPS) / sizeof(STEPS[0]);

Target target = Target::LATERAL;
Gain gain = Gain::KP;
int stepIdx = 1; // starts at 0.1

// Copy the starting gains from your ControllerSettings so tuning starts from your current values
void init(const lemlib::ControllerSettings& lat, const lemlib::ControllerSettings& ang) {
    lateral = {lat.kP, lat.kI, lat.kD, lat.windupRange};
    angular = {ang.kP, ang.kI, ang.kD, ang.windupRange};
}

Gains& current() { return (target == Target::LATERAL) ? lateral : angular; }

// bruh you cant directly modify that, how did this work earlier?????
/*
// Push our gains into the chassis' public PID objects
void apply() {
    if (target == Target::LATERAL) {
        chassis.lateralPID.kP = lateral.kP;
        chassis.lateralPID.kD = lateral.kD;
    } else {
        chassis.angularPID.kP = angular.kP;
        chassis.angularPID.kD = angular.kD;
    }
}*/

void adjust(int direction) {
    Gains& g = current();
    float& value = (gain == Gain::KP) ? g.kP : g.kD;
    value += direction * STEPS[stepIdx];
    if (value < 0) value = 0; // gains shouldn't go negative
    // apply(); // broken af!!!
}

void changeStep(int direction) {
    stepIdx += direction;
    if (stepIdx < 0) stepIdx = 0;
    if (stepIdx >= NUM_STEPS) stepIdx = NUM_STEPS - 1;
}

void runTest() {
    if (chassis.isInMotion()) return;
    chassis.setPose(0, 0, 0);
    if (target == Target::LATERAL) {
        chassis.moveToPoint(0, 72, 4000); // async by default, so Y can cancel it
    } else {
        chassis.turnToHeading(90, 4000);
    }
}

void stopAndReset() {
    chassis.cancelAllMotions();
    chassis.setPose(0, 0, 0);
}

// Controller screen: 3 lines, 15 characters each. Controller prints are rate limited
// (~50 ms between prints), so only redraw when something changed.
void display() {
    Gains& g = current();
    const char* name = (target == Target::LATERAL) ? "LATERAL" : "ANGULAR";

    master.print(0, 0, "%s s:%.2f     ", name, STEPS[stepIdx]);
    pros::delay(50);
    master.print(1, 0, "%cP: %.2f       ", gain == Gain::KP ? '>' : ' ', g.kP);
    pros::delay(50);
    master.print(2, 0, "%cD: %.2f       ", gain == Gain::KD ? '>' : ' ', g.kD);
    pros::delay(50);

    pros::lcd::print(0, "%s s:%.2f     ", name, STEPS[stepIdx]);
    pros::lcd::print(1, "%cP: %.2f       ", gain == Gain::KP ? '>' : ' ', g.kP);
    pros::lcd::print(2, "%cD: %.2f       ", gain == Gain::KD ? '>' : ' ', g.kD);

    // Full readout in the PROS terminal too
    printf("[%s] kP=%.3f kD=%.3f step=%.2f\n", name, g.kP, g.kD, STEPS[stepIdx]);
}

} // namespace tuner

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

void pidSlopTuner(){
    bool dirty = true; // draw once at the start
    while (true) {
        // ---- Tuning buttons (new-press = fires once per press, not while held) ----
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_UP)) {
            tuner::adjust(+1);
            dirty = true;
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_DOWN)) {
            tuner::adjust(-1);
            dirty = true;
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
            tuner::changeStep(+1);
            dirty = true;
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_LEFT)) {
            tuner::changeStep(-1);
            dirty = true;
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
            tuner::gain = (tuner::gain == tuner::Gain::KP) ? tuner::Gain::KD : tuner::Gain::KP;
            dirty = true;
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            tuner::target = (tuner::target == tuner::Target::LATERAL) ? tuner::Target::ANGULAR
                                                                      : tuner::Target::LATERAL;
            dirty = true;
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
            tuner::runTest();
        }
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_Y)) {
            tuner::stopAndReset();
        }

        // ---- Optional driving (skipped while a test motion is running) ----
        if (!chassis.isInMotion()) {
            int leftY = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
            int rightX = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
            chassis.arcade(leftY, rightX);
        }

        if (dirty) {
            // tuner::display(); // takes ~150 ms because of controller rate limits
            dirty = false;
        }

        pros::delay(20);
    }
}

bool wedgeState = false;
// default op-control code for lemlib
void opcontrol() {

    // LIFT EXAMPLE
    // lift.setTarget(0.6);
    // while(!lift.isInTolerance()) { pros::delay(20); }

    if(pidTuning) { pidSlopTuner(); } // VIBE CODED SLOP - David

    // for tuning teleop control stuff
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
	    if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) toggle_motor.move(127);
	    else toggle_motor.move(0);

        // lift controls
        if (master.get_digital(pros::E_CONTROLLER_DIGITAL_R1))              lift.setPctVel(lift_pwr);	// lift_motors.move(127 * lift_pwr);
    	else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_L1))         lift.setPctVel(-lift_pwr);  // lift_motors.move(-127 * lift_pwr);
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN))       lift.setTarget(0);
        else if (master.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT))      lift.setTarget(0.2);
        else if (!lift.getTarget().has_value() || lift.isInTolerance())
        {
            lift.setPctVel(0);
            lift.brakeMotors(MOTOR_BRAKE_BRAKE);
        }

        // wedges
        if (master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_B)) {
            wedgeState = !wedgeState;
            wedge1.set_value(wedgeState);
            wedge2.set_value(wedgeState);
        }

        // delay to save resources
        pros::delay(10);
    }
}

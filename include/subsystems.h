#pragma once

#include "lemlib/api.hpp" // IWYU pragma: keep

#include "subsystems/lift.h"
// #include "subsystems/claw.h"

// controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

// IMU
pros::Imu imu(7);

// drivetrain motor groups
pros::MotorGroup left_motor_group({-1, -3, -4}, pros::MotorGearset::blue);  // left motor group
pros::MotorGroup right_motor_group({9, 8, 19}, pros::MotorGearset::blue);   // right motor group

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motor_group,
                              &right_motor_group,
                              11.25,
                              2.702205,
                              450,
                              2
);

// tracking wheel setup
pros::Rotation horizontal_rotational(-15);

lemlib::TrackingWheel horizontal_tracker(
                                &horizontal_rotational,     // tracking port
                                2.6873975,   // diameter
                                0                     // offset
                            );

// pros::Rotation vertical_rotational(16);

/* This doesn't exist
lemlib::TrackingWheel vertical_tracker(
                                &left_motor_group,
                                lemlib::Omniwheel::NEW_275,
                                5.75,
                                450
                            );
*/
// odom settings
lemlib::OdomSensors odom_sensors(
                            nullptr,      // vertical tracking wheel 1, set to null
                            nullptr,                // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            &horizontal_tracker,    // horizontal tracking wheel 1
                            nullptr,                // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu                    // inertial sensor
                        );

// lateral PID controller
lemlib::ControllerSettings lateral_controller(
                                              15, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              20, // derivative gain (kD)
                                              0, // anti windup
                                              2, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              5, // large error range, in inches
                                              400, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(
                                              4.1, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              27, // derivative gain (kD)
                                              0, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              300, // large error range timeout, in milliseconds
                                              0 // maximum acceleration (slew)
);

// create the chassis
lemlib::Chassis chassis(
                        drivetrain,         // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        odom_sensors        // odometry sensors
);

// lift motors
pros::MotorGroup lift_motors({20, -21}, pros::MotorGearset::red);

// lift rotational sensor
pros::Rotation lift_sensor(11); // resting position is about ~50 degrees below level.

// lift PID object (THIS COULD BE TUNED BETTER, I DIDN'T HAVE MUCH TIME)
lemlib::PID lift_pid(502, 7.5, 1850, 0.10, true);  // kp of about 127 would result in maximum response at maximum error; 450 is max response at 0.104 percent error

// lift subsystem object
LiftSubsystem lift(
                    lift_motors,    // lift motor group
                    -50,            // intial angle position
                    lift_sensor,    // lift rotational sensor
                    lift_pid        // lift pid object
);

// claw motor
pros::Motor claw_motor(-2, pros::MotorGearset::green);

// toggle motor
pros::Motor toggle_motor(10, pros::MotorGearset::green);

// optical sensor for toggle mechanism
pros::Optical toggle_vision(18);

// distance sensors
pros::Distance front_dist(12);
pros::Distance back_dist(6);
pros::Distance left_dist(5);
pros::Distance right_dist(17);

// wedges
pros::adi::DigitalOut wedge1('A', false);
pros::adi::DigitalOut wedge2('B', false);

pros::Task *subsystem_periodics_task = nullptr;

// run the subsystem periodic functions, periodically
void intitalize_subsystem_periodics(void) {
    if (subsystem_periodics_task != nullptr) return;    // only create task if it doesn't exist
    subsystem_periodics_task = new pros::Task {[=] {
        while (true) {
            lift.periodic();

            pros::delay(10);    // save resources + consistent delay
        } 
    }};
}

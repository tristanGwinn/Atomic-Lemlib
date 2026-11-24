#pragma once

#include "lemlib/api.hpp" // IWYU pragma: keep

#include "subsystems/lift.h"
#include "subsystems/claw.h"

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
                              11.5,
                              lemlib::Omniwheel::NEW_275,
                              450,
                              2
);

// tracking wheel setup

pros::Rotation horizontal_rotational(15);

lemlib::TrackingWheel horizontal_tracker(
                                &horizontal_rotational,     // tracking port
                                lemlib::Omniwheel::NEW_2,   // diameter
                                -0.188                      // offset
                            );

// pros::Rotation vertical_rotational(16);

lemlib::TrackingWheel vertical_tracker(
                                &left_motor_group,
                                lemlib::Omniwheel::NEW_275,
                                5.75,
                                450
                            );

// odom settings
lemlib::OdomSensors odom_sensors(
                            &vertical_tracker,      // vertical tracking wheel 1, set to null
                            nullptr,                // vertical tracking wheel 2, set to nullptr as we are using IMEs
                            &horizontal_tracker,    // horizontal tracking wheel 1
                            nullptr,                // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu                    // inertial sensor
                        );

// lateral PID controller
lemlib::ControllerSettings lateral_controller(
                                              15, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              3.3, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in inches
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in inches
                                              500, // large error range timeout, in milliseconds
                                              20 // maximum acceleration (slew)
);

// angular PID controller
lemlib::ControllerSettings angular_controller(
                                              2.46, // proportional gain (kP)
                                              0, // integral gain (kI)
                                              10.95, // derivative gain (kD)
                                              3, // anti windup
                                              1, // small error range, in degrees
                                              100, // small error range timeout, in milliseconds
                                              3, // large error range, in degrees
                                              500, // large error range timeout, in milliseconds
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
pros::Rotation lift_sensor(11); // resting position is about 50 degrees below level.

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
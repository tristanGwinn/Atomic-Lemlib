#pragma once

#include "lemlib/api.hpp" // IWYU pragma: keep

#include "subsystems/lift.h"
#include "subsystems/claw.h"

// controller
pros::Controller master(pros::E_CONTROLLER_MASTER);

// drivetrain motors
pros::MotorGroup left_motors({-1, -14}, pros::MotorGearset::blue);
pros::MotorGroup right_motors({9, 10}, pros::MotorGearset::blue);
// IMU
pros::Imu imu(15);

// drivetrain settings
lemlib::Drivetrain drivetrain(&left_motors, // left motor group
                              &right_motors, // right motor group
                              11.5, // 10 inch track width
                              lemlib::Omniwheel::NEW_275, // using new 4" omnis
                              450, // drivetrain rpm is 360
                              2 // horizontal drift is 2 (for now)
);

// tracking wheel setup

pros::Rotation horizontal_rotational(17);

lemlib::TrackingWheel horizontal_tracker(
                                &horizontal_rotational,     // tracking port
                                lemlib::Omniwheel::NEW_2,   // diameter
                                -3.0                        // offset
                            );

pros::Rotation vertical_rotational(16);

lemlib::TrackingWheel vertical_tracker(
                                &vertical_rotational,         // tracking port
                                lemlib::Omniwheel::NEW_2,  // diameter
                                1.875                      // offset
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
                        drivetrain, // drivetrain settings
                        lateral_controller, // lateral PID settings
                        angular_controller, // angular PID settings
                        odom_sensors // odometry sensors
);

pros::MotorGroup lift_motors({19, -11}, pros::MotorGearset::blue); // lift motors
const double lift_winch_diameter = 0.75;    // in inches
lemlib::PID lift_pid(2.0, 0, 0.15, 0);
LiftSubsystem lift(
                lift_motors,
                lift_winch_diameter,
                lift_pid
);

pros::Motor claw_motor(12);      // claw open-close motor | forward = close
pros::Motor intake_motor(20);    // claw intake motor | forward = in
ClawSubsystem claw(
                claw_motor,
                intake_motor
);

pros::Motor toggle_right(13);
pros::Motor toggle_left(-18);

inline void updateSubsystemPeriodics(){
    lift.periodic();
    claw.periodic();
}

// im kinda dumb this is probably very be memory safe. here be dragons i guess
[[noreturn]] void update_periodics_loop() {
	// Loop forever
	while (true) {
		// Store the start time
		auto start_time = pros::millis();

		// Update subsystem periodics 
		// This might be an expensive(Time wise) computation
		updateSubsystemPeriodics();

		// Use delay until if this computation ends up being expensive, keeping loop time in check
		pros::c::task_delay_until(&start_time, 10);
	}
}

inline void freeSubsystems(){
    lift.brakeMotors(pros::motor_brake_mode_e::E_MOTOR_BRAKE_BRAKE);
    lift.removeTarget();

    claw.removeClawTarget();
    claw.setIntakePct(0);
}
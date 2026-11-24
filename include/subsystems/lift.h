#pragma once

#include <optional>
#include "lemlib/api.hpp" // IWYU pragma: keep

// This is a subsystem class for the cascade lift
class LiftSubsystem {
    private:
        pros::v5::MotorGroup &motor;
        
        double resting_angle_offset;

        double percent_tolerance;

        lemlib::PID pid;

        double position = 0;

        std::optional<double> target;

        pros::Task *lift_pid_task = nullptr;

    public:
        explicit LiftSubsystem(pros::v5::MotorGroup &motors, double offset, const lemlib::PID &pid, double tolerance)
         : motor(motors), resting_angle_offset(offset), pid(pid), percent_tolerance(tolerance) {
            motor.tare_position_all();    // tare encoders upon initialization
        }

        /*void move_to_position(double target, bool async = false) {
            this->target = target;
            lift_pid_task->
            lift_pid_task = new pros::Task([&]() {
                while (this->target.has_value() && this->target.value() == target){
                    
                }
            });
        }*/

        double getPosition() {
            return 0;
        }

        double getTarget() {
            return 0;
        }

        void setTarget(double target) {
            if (this->target != target) pid.reset();
            this->target = target;
        }

        void setPctVel(double pct) {
            motor.move(pct);
        }

        void brakeMotors(pros::motor_brake_mode_e brake_mode) {
            target = std::nullopt;
            motor.set_brake_mode(brake_mode);
            motor.brake();
        }

        ~LiftSubsystem() = default;
};

#pragma once

#include <optional>
#include "lemlib/api.hpp" // IWYU pragma: keep

// This is a subsystem class for the cascade lift
class LiftSubsystem {
    private:
        pros::v5::MotorGroup &motor;
        
        double winch_diameter;
        // bool isWinchWound = false;

        lemlib::PID pid;

        double position = 0;

        std::optional<double> target;

    public:
        explicit LiftSubsystem(pros::v5::MotorGroup &motors, double diameter, const lemlib::PID &pid)
         : motor(motors), winch_diameter(diameter), pid(pid) {
            motor.tare_position_all();    // tare encoders upon initialization
        }

        void periodic() {
            position = getPosition();

            // if the motor is not powered and a target is set, move with the PID controller 
            if (target.has_value()) {
                const auto control_out = pid.update(position - target.value());
                motor.move(control_out); 
            } else {
                // why did i write this ts is dumb
                // motor.move(0); 
            }
        }

        double getPosition() {
            return M_PI * winch_diameter * motor.get_position(0) / 360;
        }

        double getTarget() {
            return target.value_or(-1);
        }

        void removeTarget() {
            this->target = std::nullopt;
        }

        void setTarget(double target) {
            if (this->target != target) pid.reset();
            this->target = target;
        }

        void setPct(double pct) {
            removeTarget();
            motor.move(pct * 127);
        }

        void brakeMotors(pros::motor_brake_mode_e brake_mode) {
            target = std::nullopt;
            motor.set_brake_mode(brake_mode);
            motor.brake();
        }

        ~LiftSubsystem() = default;
};

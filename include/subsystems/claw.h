#pragma once

#include <optional>
#include "lemlib/api.hpp" // IWYU pragma: keep

class ClawSubsystem {
    private:
        pros::v5::Motor &claw_motor;
        pros::v5::Motor &intake_motor;

        double position = 0;
        double prev_position = 0;

        double claw_max_pct = 0.7;
        double intake_max_pct = 1.0;

        bool closed = true;
        std::optional<bool> target;

        int settle_ticks = 0;

    public:
        explicit ClawSubsystem(pros::v5::Motor &claw_motor, pros::v5::Motor &intake_motor)
         : claw_motor(claw_motor), intake_motor(intake_motor) {
            // tare encoders upon initialization
            claw_motor.tare_position();
            intake_motor.tare_position();
        }

        void periodic() {
            position = getClawPosition();
 
            // if the motor is not powered and a target is set, move with the PID controller 
            if (target.has_value()) {
                if (target.value() == closed)
                {
                    brakeClawMotor(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD);
                } 
                else if (target.value())    // target is closed 
                {
                    claw_motor.move(claw_max_pct * 127);
                }
                else    // target is false = open (or evil magic)
                {
                    claw_motor.move(-claw_max_pct * 127);
                }
            }

            if (position == prev_position && target.has_value()) settle_ticks++;
            if (settle_ticks >= 25) closed = target.value();

            prev_position = position;
        }

        double getClawPosition() {
            return claw_motor.get_position();
        }

        bool getTargetState() {
            return closed;
        }

        bool isAtTarget() {
            return closed == target.value();
        }

        void setTargetState(bool target) {
            if (this->target != target) settle_ticks = 0;   // if target is changes, reset the settle counter
            this->target = target;
        }

        void removeClawTarget() {
            this->target = std::nullopt;
            settle_ticks = 0;
        }

        void brakeClawMotor(pros::motor_brake_mode_e brake_mode) {
            target = std::nullopt;
            claw_motor.set_brake_mode(brake_mode);
            claw_motor.brake();
        }

        void brakeIntakeMotor(pros::motor_brake_mode_e brake_mode) {
            intake_motor.set_brake_mode(brake_mode);
            intake_motor.brake();
        }

        void setIntakePct(double pct) {
            intake_motor.move(pct * 127);
        }

        ~ClawSubsystem() = default;
};

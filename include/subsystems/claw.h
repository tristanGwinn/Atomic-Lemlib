#pragma once

#include <optional>
#include "lemlib/api.hpp" // IWYU pragma: keep
#include <cmath>

class ClawSubsystem {
    private:
        pros::v5::Motor &claw_motor;
        pros::v5::Motor &intake_motor;

        double position = 0;
        double prev_position = 0;

        double claw_max_pct = 0.7;
        double intake_max_pct = 1.0;

        bool closed = false;
        std::optional<bool> target;

        int settle_ticks = 0;

        double hold_pct = 0.4;

        bool settled = false;
        double open_hold_pct = 0.1;   // gentle push toward the stop once open

    public:
        explicit ClawSubsystem(pros::v5::Motor &claw_motor, pros::v5::Motor &intake_motor)
         : claw_motor(claw_motor), intake_motor(intake_motor) {
            // tare encoders upon initialization
            claw_motor.tare_position();
            intake_motor.tare_position();
        }

        bool hold = true;

        void periodic() {
            position = getClawPosition();

            setIntakePct(target.value_or(false) ? intake_max_pct : 0.0);
            if (!target.has_value()) return;

            // only look for "settled" until it latches for this target
            if (!settled) {
                if (std::fabs(position - prev_position) <= 0.5) settle_ticks++;
                else settle_ticks = 0;

                if (settle_ticks >= 25) {
                    settled = true;
                    closed = target.value();
                }
            }
            prev_position = position;

            if (target.value()) {
                // closing: full power until settled, then a lighter squeeze
                claw_motor.move((settled ? hold_pct : claw_max_pct) * 127);
            } else {
                // opening: full power until settled, then a gentle push on the stop
                claw_motor.move((settled ? -open_hold_pct : -claw_max_pct) * 127);
            }
        }

        bool isAtTarget() {
            return target.has_value() && settled;
        }

        void setTargetState(bool target) {
            if (this->target != target) {
                settle_ticks = 0;
                settled = false;     // new target, so start detecting again
            }
            this->target = target;
        }

        double getClawPosition() {
            return claw_motor.get_position();
        }

        bool getTargetState() {
            return closed;
        }

        void removeClawTarget() {
            this->target = std::nullopt;
            settle_ticks = 0;
            settled = false;
        }

        void brakeClawMotor(pros::motor_brake_mode_e brake_mode) {
            target = std::nullopt;
            settle_ticks = 0;
            settled = false;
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

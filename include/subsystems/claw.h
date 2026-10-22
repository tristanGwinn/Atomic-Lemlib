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

        bool closed = false;
        std::optional<bool> target;

        int settle_ticks = 0;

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
            
            // if the the desired state is closed
            if (target.value_or(0)){ this->setIntakePct(intake_max_pct); }
            else { this->setIntakePct(0.0); }
 
            // if the motor is not powered and a target is set, move with the PID controller 
            if (target.has_value()) {

                if (abs(position - prev_position) <= 0.5) settle_ticks++;
                else closed != target;  // is the position has changed update the status is not equal to the state

                if (target.value() == closed)
                {
                    hold ? 
                        claw_motor.set_brake_mode(pros::motor_brake_mode_e::E_MOTOR_BRAKE_HOLD)
                    :   closed ? claw_motor.move(0.4) : claw_motor.move(-0.05);
                    
                    claw_motor.brake();
                    // closed ? claw_motor.move(0.4) : claw_motor.move(-0.05);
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

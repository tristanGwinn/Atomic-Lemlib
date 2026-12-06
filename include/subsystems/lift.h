#pragma once

#include <optional>
#include <atomic>

#include "lemlib/api.hpp" // IWYU pragma: keep

// #include <mutex>

// This is a subsystem class for the cascade lift
class LiftSubsystem {
    private:
        pros::v5::MotorGroup &motor;
        pros::Rotation &rotation_sensor;
        lemlib::PID &pid;
        
        // the absolute angle starting position, relative to horizontal, in degrees
        double angle_offset;

        double angle_position = 0;
        std::atomic<double> position = 0;    // this is a percentage of max height

        pros::Mutex error_mutex;
        double error = 0;

        std::atomic<double> pctVel = 0;       

        pros::Mutex target_mutex;
        std::optional<double> target{std::nullopt};
        float response_tolerance = 0.035;

        // This task is for functionality that needs to be executed in an ordered, periodic, fashion. For example, getting the lift target and executing pid movement
        pros::Task *periodic_task = nullptr;

        void trackPosition(){
            // the position of the lift as a percentage of the maximum height can be found with
            // this formula: position = [ sin(theta + offset) - sin(offset) ] / [ 2 |sin(offset)| ]

            // were gonna use this value a few times
            const double sin_offset_angle = sin(angle_offset * M_PI / 180);

            // read the sensor value (coverted to degrees; the sensor outputs in CENTIdegrees )
            angle_position = rotation_sensor.get_angle() / 100;
            if (angle_position > 355.0) angle_position = 0; // prevent error due to wrap-around

            // find the un-normalized position
            double calculated_position = sin((angle_position + angle_offset) * M_PI / 180) - sin_offset_angle;

            // normalize the position value
            calculated_position /= 2 * fabs(sin_offset_angle);

            // store the new position value
            position.store(calculated_position);

            std::cout << "lift sensor angle: " << angle_position << std::endl;
            std::cout << "lift position: " << calculated_position << std::endl;
        }

        void applyPidControl(){
            const auto pid_target = this->getTarget();// read the target value
            if (pid_target.has_value()){    // if no target exists, the lift can be freed up
                error_mutex.take();

                error = pid_target.value() - this->position.load();
                if (fabs(error) >= response_tolerance * 0.8) {
                    const auto output = pid.update(error);
                    motor.move(output); // apply the pid output
                    pctVel.store((fabs(output) > 1) ? fabs(output) : output); 
                }
                else {
                    motor.set_brake_mode(MOTOR_BRAKE_HOLD);
                    motor.move(0);
                    motor.brake();
                }

                error_mutex.give();
            }
        }

    public: 
        explicit LiftSubsystem(pros::v5::MotorGroup &motors, double angle_offset, pros::Rotation &rotation_sensor, lemlib::PID &pid)
         : motor(motors), angle_offset(angle_offset), rotation_sensor(rotation_sensor), pid(pid){
            // tare encoders upon initialization
            motor.tare_position_all(); 
            rotation_sensor.reset_position();
        }

        // doing this bcs atomics and mutexes confuse the everloving shit out of me
        void periodic(){    
            if (periodic_task == nullptr) {     // only create task if it doesn't exist
            periodic_task = new pros::Task {[=] {
                while(1){
                    this->trackPosition();
                    if(!pros::competition::is_disabled()) this->applyPidControl();
                
                    pros::delay(10);    // save resources
                }
            }};
            }
        }

        double getPosition() {
            return position.load();
        }

        double getPct(){
            return pctVel.load();
        }

        std::optional<double> getTarget() {
            target_mutex.take();
            auto value = target;
            target_mutex.give();
            return value;
        }

        bool isInTolerance(){
            error_mutex.take();
            float e = error;
            error_mutex.give();
            return fabs(e) >= response_tolerance;
        }

        void setTarget(std::optional<double> value, double tolerance = 0.03) {
            target_mutex.take();
            if (target != value) { 
                pid.reset();
                if (1 < value) value = 0;
                this->target = ( value > 1.0 ? 1.0 : value);
            }
            this->response_tolerance = tolerance;
            pctVel.store(0);
            target_mutex.give();
        }

        void removeTarget(){
            this->setTarget(std::nullopt);
        }

        void setPctVel(double pct) {
            if (this->getTarget().has_value()) this->removeTarget();    // remove the pesky pid target

            if (pctVel.load() == pct) return; // ignore if this value is already set
            motor.move(127 * pct);
            
            if (fabs(pct) > 1) pct /= fabs(pct);
            pctVel.store(pct);
        }

        void brakeMotors(pros::motor_brake_mode_e brake_mode) {
            this->removeTarget();
            motor.set_brake_mode(brake_mode);
            motor.brake();
        }

        ~LiftSubsystem() = default;
};

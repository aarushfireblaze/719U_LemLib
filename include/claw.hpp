#pragma once

#include <atomic>
#include "main.h"
#include "robot_config.hpp"

namespace clawControl {
enum class Command { None, Stop, OpenHeld, CloseHeld, CloseTimed };
inline std::atomic<Command> pending{Command::None};
}

inline void setClawManual(bool opening, bool closing) {
    using clawControl::Command;
    if (opening == closing) clawControl::pending = Command::Stop;
    else clawControl::pending = opening ? Command::OpenHeld : Command::CloseHeld;
}
inline void openClaw() { clawControl::pending = clawControl::Command::OpenHeld; }
inline void closeClaw() { clawControl::pending = clawControl::Command::Stop; }
inline void closeClawSpin() { clawControl::pending = clawControl::Command::CloseTimed; }
// Spins the claw closed (+clawPower) until another claw command, e.g. closeClaw() to stop.
inline void spinClawClosed() { clawControl::pending = clawControl::Command::CloseHeld; }

inline void startClawControl() {
    static pros::Task task([] {
        using clawControl::Command;
        pros::Motor motor(config::clawMotorPort);
        motor.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
        motor.brake();
        auto active = Command::Stop;
        std::uint32_t started = 0;
        while (true) {
            auto requested = clawControl::pending.exchange(Command::None);
            const auto now = pros::millis();
            if (pros::competition::is_disabled()) {
                requested = Command::Stop;
            } else if (requested == Command::None &&
                       active == Command::CloseTimed && now - started >= config::clawCloseSpinMs) {
                requested = Command::Stop;
            }

            if (requested != Command::None && requested != active) {
                active = requested;
                started = now;
                if (active == Command::Stop) {
                    motor.brake();
                } else {
                    const bool opening = active == Command::OpenHeld;
                    motor.move(opening ? -config::clawPower : config::clawPower);
                }
            }
            pros::delay(10);
        }
    });
}

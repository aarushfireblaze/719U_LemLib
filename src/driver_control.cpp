#include <cstdint>
#include "main.h"
#include "drivetrain.hpp"
#include "lift.hpp"
#include "claw.hpp"

namespace {
// A claw button counts as released only after it has been up for this long. Easing off the
// button for a moment (a quick blip) no longer stops or opens the claw.
constexpr std::uint32_t clawReleaseMs = 150; // TUNE: raise for more tolerance, lower for snappier release

// Pressed now, or released less than clawReleaseMs ago.
bool heldWithTolerance(bool pressed, std::uint32_t& lastPressed) {
    const auto now = pros::millis();
    if (pressed) lastPressed = now;
    return lastPressed != 0 && now - lastPressed < clawReleaseMs;
}
} // namespace

void opcontrol() {
    pros::lcd::set_text(6, "Mode: DRIVER starting");
    pros::Controller controller(pros::E_CONTROLLER_MASTER);
    chassis.cancelAllMotions();
    lift.LiftStop();
    closeClaw();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    pros::lcd::set_text(6, "Mode: DRIVER active");

    while (true) {
        const int throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        const int turn = -controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        // Bias 0.7 leans toward turning when throttle + turn exceed motor power: tighter turns at full speed.
        chassis.arcade(throttle, turn, false, 0.7);
        const bool up = controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
        const bool down = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);
        static unsigned int displayTicks = 0;
        if (++displayTicks % 10 == 0)
            pros::lcd::print(7, "Stick %d/%d Lift %d/%d", throttle, turn, up, down);
        if (up == down) lift.LiftStop(); // Both held or both released: hold.
        else if (up) lift.LiftUp();
        else lift.LiftDown();
        static std::uint32_t openPressedAt = 0, closePressedAt = 0;
        setClawManual(heldWithTolerance(controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y), openPressedAt),
                      heldWithTolerance(controller.get_digital(pros::E_CONTROLLER_DIGITAL_B), closePressedAt));
        pros::delay(10);
    }
}

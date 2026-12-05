#include <atomic>
#include <cstdint>
#include "main.h"
#include "drivetrain.hpp"
#include "robot_config.hpp"
#include "lift.hpp"
#include "claw.hpp"

// // ---------- Auton selector ----------
// // Press A on the controller to switch between MATCH and SKILLS. Works any time the robot is
// // disabled while connected to field control or a competition switch, no matter whether the
// // program was started before or after plugging in. The choice shows on controller line 1.
// // Defaults to MATCH (also when nothing is connected). autonomous() reads the latest choice.
// namespace {
// enum class Auton { Match, Skills };
// std::atomic<Auton> selectedAuton{Auton::Match};

// const char* autonName(Auton auton) { return auton == Auton::Skills ? "SKILLS" : "MATCH "; }

// // Own background task instead of competition_initialize(), which PROS only runs at certain
// // moments. Only reads A and writes the screen while disabled, so it never touches the
// // controller during autonomous or driver control.
// void startAutonSelector() {
//     static pros::Task task([] {
//         pros::Controller controller(pros::E_CONTROLLER_MASTER);
//         std::uint32_t lastPrint = 0;
//         while (true) {
//             if (pros::competition::is_connected() && pros::competition::is_disabled()) {
//                 bool changed = false;
//                 if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
//                     selectedAuton = selectedAuton == Auton::Match ? Auton::Skills : Auton::Match;
//                     changed = true;
//                 }
//                 // Reprint on change, and every 500 ms in case a write was dropped by the radio.
//                 if (changed || pros::millis() - lastPrint >= 500) {
//                     controller.print(0, 0, "Auton: %s (A)", autonName(selectedAuton));
//                     lastPrint = pros::millis();
//                 }
//             }
//             pros::delay(50); // Controller screen accepts one write per 50 ms.
//         }
//     });
// }
// } // namespace

void initialize() {
    pros::lcd::initialize();
    pros::lcd::set_text(0, "Starting lift...");
    lift.Initialize();
    startClawControl();
    pros::lcd::set_text(6, "Lift initialized; calibrating");
    pros::lcd::set_text(0, config::imuInstalled ? "Calibrating: keep robot still"
                                              : "Starting: IMU disabled");
    chassis.calibrate(config::imuInstalled);
    pros::lcd::set_text(6, "Ready; waiting for driver mode");
    // startAutonSelector();

    static pros::Task screenTask([] {
        // No controller screen writes: printing or clearing would cover the match timer.
        while (true) {
            const auto pose = chassis.getPose();
            pros::lcd::print(0, "X: %.2f in", pose.x);
            pros::lcd::print(1, "Y: %.2f in", pose.y);
            pros::lcd::print(2, "Heading: %.2f deg", pose.theta);
            // Lift telemetry disabled while testing chassis turning.
            // pros::lcd::print(3, "Lift: %.1f deg", lift.LiftPos.load());
            // pros::lcd::print(4, "Lift enc: %.1f / %.1f", lift.LeftMotorPos.load(), lift.RightMotorPos.load());
            // pros::lcd::print(5, "Lift: %s", lift.Faulted.load() ? "FAULT - stopped" :
            //                  lift.EncoderMismatch.load() ? "encoder difference" : "ready");
            pros::delay(200);
        }
    });
}

void disabled() {
    closeClaw();
    lift.LiftStop();
    pros::lcd::set_text(6, "Competition: DISABLED");
}

void competition_initialize() {}

// ---------- Match auton ----------
void matchAuton() {
    lift.LiftStop();
    closeClaw();
    const auto started = pros::millis();
    // Field coordinates in inches, field center = (0, 0), same as path.jerryio.
    // Start facing west and back up to the scoring lane.
    chassis.setPose(-61.2, 0, 270);
    // Not chained: settles exactly on x = -47.2. Chaining (minSpeed 30) left it still moving at
    // the handoff, and with the toggle disabled that momentum carried it past -47.2 into the turn.
    chassis.moveToPoint(-47.2, 0, 2000, {.forwards = false}, false);
    // DISABLED: toggle sequence (hit the toggle twice) and return to the scoring lane.
    // chassis.moveToPoint(-63, 0, 1500, {.minSpeed = 100, .earlyExitRange = 0.5}, false);
    // // Back off ~10 in from wherever the toggle actually stopped the robot (not a fixed x).
    // // Chained: exits 2 in early while still moving at 40+, so it flows straight into the second hit
    // // (momentum carries it ~1-2 in more, so the real back-off is still about 10 in).
    // // TUNE: + 10 = back-off distance; lower earlyExitRange if it doesn't back off far enough.
    // const float toggleX = chassis.getPose().x;
    // chassis.moveToPoint(toggleX + 10, 0, 1200, {.forwards = false, .minSpeed = 40, .earlyExitRange = 2}, false);
    // chassis.moveToPoint(-63, 0, 2000, {.minSpeed = 100, .earlyExitRange = 0.5}, false);
    // chassis.moveToPoint(-46.978, 0, 2000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 3}, false);

    // // Score the preload in the upper red Goal. Lift starts rising as the drive starts.
    // turnToPoint aims at the goal from wherever the back-up ended, and fully settles
    // (no minSpeed/earlyExitRange) so the preload drive starts lined up.
    spinClawClosed(); // Claw spins closed from here (during the turn and drive) until stopped below.
    chassis.turnToPoint(-49, -16.64, 1000, {}, false);
    spinClawClosed(); // Claw spins closed from here (during the turn and drive) until stopped below.
    lift.LiftUpFor(500); // Raises for 500 ms then holds on its own; returns instantly so the drive starts now.
    chassis.moveToPoint(-49, -16.0, 1000, {}, false);
    closeClaw(); // Stop the claw spin right before the lift comes down to score.
    lift.LiftDown();
    pros::delay(800); // TUNE: how long the lift lowers.
    lift.LiftStop();
    openClaw();
    pros::delay(200);
    // Finish lowering during the back-up and turn so the lift is fully down for the first cup.
    // Lowering runs at 60% speed, so 500 ms up takes ~830 ms down; the 600 ms above isn't enough.
    lift.LiftDownFor(500); // TUNE: nonblocking; raise if the lift still isn't all the way down.

    // ---- Match auton stops after scoring the preload pin. Everything below is commented out. ----
//     // // Back up to the center line, chained into the turn: exit 3 in early while still moving
//     // so the turn starts without stopping. TUNE: raise minSpeed/earlyExitRange for a faster
//     // handoff; lower them if the robot coasts past the center line.
    chassis.moveToPoint(-46.978, 0, 2000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 3}, false);

    closeClaw();
//     // Face the first cup and drive to it in ONE move.
//     // Turn: turnToPoint aims at the exact cup point (not the pin center) from wherever the chained
//     // back-up ended, so the drive below is a straight line with almost no heading correction.
//     // From the nominal spot (-46.978, 0) that heading is ~136.6 deg. No minSpeed/earlyExitRange,
//     // so it fully settles (within 1 deg for 100 ms) before driving.
    chassis.turnToPoint(-30, -20.57, 1000, {}, false);
    openClaw();
//     // Drive: no minSpeed/earlyExitRange, so the lateral PID slows down on its own near the cup:
//     // speed = kP (5.35) * inches left, capped at maxSpeed. With maxSpeed 60 it cruises at 60
//     // until ~11 in out, then ramps down (~27 at 5 in, ~11 at 2 in) and settles on t9    he cup.
//     // TUNE: maxSpeed up for a faster cruise (slowdown starts earlier: maxSpeed / 5.35 in out),
//     // down if it still bumps the cup away.
    // Drive to the cup (-29, -22) in two chained legs: fast for the first 3/4, slow for the last bit.
    // Leg 1: 3/4 of the way from (-46.978, 0), ~21.3 in, at up to 60. minSpeed 30 = leg 2's speed,
    // so it slows to 30 and hands off without stopping (earlyExitRange 1 = hand off 1 in early).
    // Async so the claw can be triggered mid-leg.
    // Claw closes 23 in from the start of leg 1 (~5.4 in before the cup), same as before.
    // waitUntil only counts the current move, so subtract leg 1's distance (it hands off at ~20.3 in).
    constexpr float clawCloseAtIn = 23;   // TUNE: inches from the start of leg 1
    constexpr float leg1ExitIn = 21.3 - 1; // leg 1 length minus earlyExitRange
    chassis.moveToPoint(-33.49, -16.5, 2000, {.maxSpeed = 60, .minSpeed = 30, .earlyExitRange = 1}, true);
    if (clawCloseAtIn < leg1ExitIn) {
        chassis.waitUntil(clawCloseAtIn);
        closeClawSpin();
    }
    chassis.waitUntilDone(); // leg 1 done
    // Leg 2: last ~7 in at up to 30; settles on the cup. Async only so the claw can fire mid-leg.
    chassis.moveToPoint(-29, -22, 1500, {.maxSpeed = 30}, true);
    if (clawCloseAtIn >= leg1ExitIn) {
        chassis.waitUntil(clawCloseAtIn - leg1ExitIn);
        closeClawSpin(); // start closing the claw while still driving in
    }
    chassis.waitUntilDone(); // everything below waits for the cup move to finish

    

    //REVERT: previous two-move approach (turn to pin center, fast leg + slow leg).
//     // Wait until the spin is almost done so the cup is gripped, then start lifting and turn
//     // while it rises. TUNE: clawLiftLeadMs = how long before the spin ends the lift starts.
//     constexpr std::uint32_t clawLiftLeadMs = 300;
//     pros::delay(config::clawCloseSpinMs - clawLiftLeadMs);
    pros::delay(200);

    lift.LiftUpFor(1000); // Nonblocking: lift rises during the turn below.
    pros::delay(200);


//     // Score it in the upper red Goal: start the lift, drive in right away, lower, release.
    chassis.turnToPoint(-43, -25, 1000, {.minSpeed = 20, .earlyExitRange = 5}, false);
    chassis.moveToPoint(-43, -25, 1000, {}, false);
    lift.LiftDown();
    pros::delay(600); // TUNE: how long the lift lowers.
    lift.LiftStop();
    openClaw();
//     pros::delay(200);
}

// ---------- Skills auton ----------
// Runs the whole match auton first, then the skills-only part.
void skillsAuton() {
    matchAuton();

    // Back up to x = -23.75, face 225, go to the corner Pin at (-46, -46): same sequence as the first cup.
    chassis.moveToPoint(-23.75, -23.54, 2000, {.forwards = false, .minSpeed = 20, .earlyExitRange = 1}, false);
    closeClaw();
    lift.LiftDownFor(120);
    chassis.turnToHeading(225, 1000, {.minSpeed = 20, .earlyExitRange = 2}, false);
    openClaw();
    // Switch to the slower approach near 60% of the line from (-23.75, -23.54) to (-42, -42).
    chassis.moveToPoint(-34.7, -34.616, 2000, {.maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 1}, false);
    chassis.moveToPoint(-46, -46, 2000, {.maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 1}, false);
    closeClaw();
    lift.LiftUpFor(500); // Lift rises during the next move; returns instantly.
    // // Face 0 and score in the upper red Goa`l from below, stopping 9 in short: start the lift, drive in, lower, release.
    chassis.turnToHeading(0, 1000, {.minSpeed = 20, .earlyExitRange = 5}, false);
    lift.LiftUpFor(500);
    chassis.moveToPoint(-49, -31.5, 2000, {}, false);
    lift.LiftDown();
    pros::delay(420); // TUNE: how long the lift lowers.
    lift.LiftStop();
    openClaw();
    pros::delay(200);
    // ---- Auton stops after scoring the second cup. Everything below is commented out. ----

//     chassis.moveToPoint(-49, -55, 2000, {.forwards = false, .maxSpeed = 100, .minSpeed = 30, .earlyExitRange = 1}, false);
//     closeClaw();
//     lift.LiftDown();
//     pros::delay(450);
//     lift.LiftStop();
//     chassis.turnToHeading(270, 1000, {.minSpeed = 20, .earlyExitRange=2}, false);
//     pros::delay(1000);
//     openClaw();
//     chassis.moveToPoint(-63, -59, 2500, {.maxSpeed = 30, .minSpeed = 20, .earlyExitRange = 1}, false);
//     closeClaw();
//     pros::delay(250);
//     lift.LiftUpFor(1200);
//     chassis.moveToPoint(-49, -59 ,2000, {.forwards = false, .maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 1}, false);
//     chassis.turnToPoint(-49, -31.5, 1000, {.minSpeed = 5, .earlyExitRange = 5}, false);
//     chassis.moveToPoint(-49, -32, 2000, {.maxSpeed = 85, .minSpeed = 30, .earlyExitRange = 1},false);
//     lift.LiftDown();
//     pros::delay(500);
//     lift.LiftStop();
//     openClaw();

//     pros::delay(250);
//     chassis.moveToPoint(-49, -48 ,2000, {.forwards = false, .maxSpeed = 40, .minSpeed = 30, .earlyExitRange = 1}, false);
//     closeClaw();
//     chassis.turnToPoint(0,0, 1000, {.minSpeed = 20, .earlyExitRange=2}, false);
//     lift.LiftDown();
//     pros::delay(1000);
//     lift.LiftStop();
//     chassis.moveToPoint(-16, -16 ,1500,  {.maxSpeed = 85, .minSpeed = 30, .earlyExitRange = 1},false);
}

void autonomous() {
    matchAuton(); // Selector disabled for now: always runs the match auton.
    // if (selectedAuton == Auton::Skills) skillsAuton();
    // else matchAuton();
}

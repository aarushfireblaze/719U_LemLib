#include "main.h"
#include "drivetrain.hpp"
#include "robot_config.hpp"
#include "lift.hpp"
#include "claw.hpp"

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

void autonomous() {

    //----------
    // MATCH AUTON
    //----------

    lift.LiftStop();
    closeClaw();
    const auto started = pros::millis();
    // Field coordinates in inches, field center = (0, 0), same as path.jerryio.
    // Start facing west and back up to the scoring lane.
    chassis.setPose(-60.2, 0, 270);
    // Every move below is chained: minSpeed + earlyExitRange hand off to the next move without
    // stopping. TUNE: lower minSpeed/earlyExitRange on a move if it overshoots its spot.
    chassis.moveToPoint(-47.2, 0, 2000, {.forwards = false, .minSpeed = 30, .earlyExitRange = 2}, false);
    // DISABLED: toggle sequence (hit the toggle twice) and return to the scoring lane.
    // chassis.moveToPoint(-63, 0, 1500, {.minSpeed = 100, .earlyExitRange = 0.5}, false);
    // // Back off 15 in from wherever the toggle actually stopped the robot (not a fixed x), so the
    // // back-up is always a real 15 in. No early exit, so it really backs the full distance.
    // const float toggleX = chassis.getPose().x;
    // chassis.moveToPoint(toggleX + 15, 0, 1500, {.forwards = false, .minSpeed = 30}, false); // TUNE: + 15 = back-off distance
    // chassis.moveToPoint(-63, 0, 2000, {.minSpeed = 100, .earlyExitRange = 0.5}, false);
    // chassis.moveToPoint(-46.978, 0, 2000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 3}, false);

    // // Score the preload in the upper red Goal. Lift starts rising as the drive starts.
    // turnToPoint aims at the goal from wherever the chained back-up ended, and fully settles
    // (no minSpeed/earlyExitRange) so the preload drive starts lined up.
    chassis.turnToPoint(-47.2, -16.64, 1000, {}, false);
    lift.LiftUpFor(500); // Raises for 500 ms then holds on its own; returns instantly so the drive starts now.
    chassis.moveToPoint(-47.2, -16.64, 1000, {}, false);
    lift.LiftDown();
    pros::delay(600); // TUNE: how long the lift lowers.
    lift.LiftStop();
    openClaw();
    pros::delay(200);
    // Finish lowering during the back-up and turn so the lift is fully down for the first cup.
    // Lowering runs at 60% speed, so 500 ms up takes ~830 ms down; the 600 ms above isn't enough.
    lift.LiftDownFor(700); // TUNE: nonblocking; raise if the lift still isn't all the way down.

    // // Back up to the center line, chained into the turn: exit 3 in early while still moving
    // so the turn starts without stopping. TUNE: raise minSpeed/earlyExitRange for a faster
    // handoff; lower them if the robot coasts past the center line.
    chassis.moveToPoint(-46.978, 0, 2000, {.forwards = false, .minSpeed = 40, .earlyExitRange = 3}, false);

    closeClaw();
    // Face the middle pin and hold the claw open for the approach.
    // turnToPoint (not turnToHeading) aims from wherever the chained back-up actually ended,
    // and has no minSpeed/earlyExitRange, so it fully settles on the pin before the approach.
    chassis.turnToPoint(-23.0, -23.0, 1000, {}, false);
    openClaw();
    // Chain through the point 60% of the way from (-46.978, 0) to (-23, -23).
    chassis.moveToPoint(-35.5912, -13.8, 2000, {.maxSpeed = 80, .minSpeed = 30, .earlyExitRange = 1}, false);
    chassis.moveToPoint(-27.5, -20.57, 2000, {.maxSpeed = 35, .minSpeed = 30, .earlyExitRange = 1}, false);
    closeClawSpin(); // Spins the claw shut for clawCloseSpinMs (1.5 s) in the background.
    // Wait until the spin is almost done so the cup is gripped, then start lifting and turn
    // while it rises. TUNE: clawLiftLeadMs = how long before the spin ends the lift starts.
    constexpr std::uint32_t clawLiftLeadMs = 300;
    pros::delay(config::clawCloseSpinMs - clawLiftLeadMs);
    lift.LiftUpFor(1000); // Nonblocking: lift rises during the turn below.
    // chassis.moveToPoint(-24, -24, 2000, {.maxSpeed = 62}, false);


    // Score it in the upper red Goal: start the lift, drive in right away, lower, release.
    chassis.turnToPoint(-43, -25, 1000, {.minSpeed = 20, .earlyExitRange = 5}, false);
    chassis.moveToPoint(-43, -25, 1000, {}, false);
    lift.LiftDown();
    pros::delay(600); // TUNE: how long the lift lowers.
    lift.LiftStop();
    openClaw();
    pros::delay(200);

    //----------
    // SKILLS AUTON ADDITION
    //----------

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

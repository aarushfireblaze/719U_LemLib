"""Host smoke test for the real opcontrol loop; hardware is replaced only in this test."""
from pathlib import Path
import shutil
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
with tempfile.TemporaryDirectory() as directory:
    temp = Path(directory)
    (temp / 'main.h').write_text(r'''
#pragma once
#include <cassert>
struct Finished {};
inline int iteration = 0;
inline constexpr int samples[][2] = {{0, 0}, {127, -127}, {-127, 127}, {42, -23}};
namespace pros {
enum { E_CONTROLLER_MASTER, E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X,
       E_MOTOR_BRAKE_COAST, E_CONTROLLER_DIGITAL_RIGHT, E_CONTROLLER_DIGITAL_DOWN,
       E_CONTROLLER_DIGITAL_Y, E_CONTROLLER_DIGITAL_B };
namespace lcd {
inline void set_text(int, const char*) {}
template<class... Args> void print(int, const char*, Args...) {}
}
struct Controller {
    explicit Controller(int id) { assert(id == E_CONTROLLER_MASTER); }
    int get_analog(int axis) {
        assert(axis == E_CONTROLLER_ANALOG_LEFT_Y || axis == E_CONTROLLER_ANALOG_RIGHT_X);
        return samples[iteration][axis == E_CONTROLLER_ANALOG_RIGHT_X];
    }
    bool get_digital(int button) {
        if (button == E_CONTROLLER_DIGITAL_Y) return iteration == 1 || iteration == 2;
        if (button == E_CONTROLLER_DIGITAL_B) return iteration == 2 || iteration == 3;
        return button == E_CONTROLLER_DIGITAL_RIGHT ? (iteration == 1 || iteration == 3)
                                                : (iteration == 2 || iteration == 3);
    }
};
// Fake clock: 10 ms per loop, starting away from 0.
inline unsigned millis() { return 1000 + iteration * 10; }
inline void delay(int ms) {
    assert(ms == 10);
    if (++iteration == 4) throw Finished{};
}
}
''')
    (temp / 'drivetrain.hpp').write_text(r'''
#pragma once
#include "main.h"
struct TestChassis {
    bool cancelled = false;
    bool coast = false;
    int calls = 0;
    void cancelAllMotions() { cancelled = true; }
    void setBrakeMode(int mode) { coast = mode == pros::E_MOTOR_BRAKE_COAST; }
    void arcade(int throttle, int turn, bool disableCurve, float bias) {
        assert(!disableCurve && bias == 0.7f);
        assert(cancelled && coast);
        assert(throttle == samples[iteration][0]);
        assert(turn == -samples[iteration][1]);
        ++calls;
    }
};
inline TestChassis chassis;
''')
    (temp / 'lift.hpp').write_text(r'''
#pragma once
#include "main.h"
struct TestLift {
    int up = 0, down = 0, stop = 0;
    void LiftUp() { assert(iteration == 1); ++up; }
    void LiftDown() { assert(iteration == 2); ++down; }
    void LiftStop() { ++stop; }
};
inline TestLift lift;
''')
    (temp / 'claw.hpp').write_text(r'''
#pragma once
#include <vector>
inline std::vector<bool> clawOpening, clawClosing;
inline void setClawManual(bool opening, bool closing) {
    clawOpening.push_back(opening);
    clawClosing.push_back(closing);
}
inline bool clawStopped = false;
inline void closeClaw() { clawStopped = true; }
''')
    (temp / 'test.cpp').write_text(r'''
#include "drivetrain.hpp"
#include "lift.hpp"
#include "claw.hpp"
void opcontrol();
int main() {
    try { opcontrol(); } catch (const Finished&) {}
    assert(chassis.calls == 4);
    assert(clawStopped); // Driver mode clears any autonomous claw command on entry.
    assert(lift.up == 1 && lift.down == 1 && lift.stop == 3);
    // Y is released on loop 3 but still counts as held: inside the release tolerance.
    assert((clawOpening == std::vector<bool>{false, true, true, true}));
    assert((clawClosing == std::vector<bool>{false, false, true, true}));
}
''')
    compiler = shutil.which('c++')
    if not compiler:
        raise SystemExit('A host C++ compiler is required')
    executable = temp / 'test'
    subprocess.run([compiler, '-std=c++17', '-I', str(temp),
                    str(root / 'src/driver_control.cpp'), str(temp / 'test.cpp'),
                    '-o', str(executable)], check=True)
    subprocess.run([str(executable)], check=True)
print('PASS: drivetrain inputs, right/down arrow holds, Y/B claw inputs with release tolerance, both/neither stop, coast, cancellation and 10 ms loop')

# CPSS Thrust Vector Control: Parametric Test Software

Arduino firmware that gimbals a liquid rocket engine nozzle in pitch and yaw, built for the thrust vector control (TVC) module at Cal Poly Space Systems (CPSS).

A test is a list of math functions. Pitch and yaw functions are written with respect to time. The duration for which the function should run is also defined. The outputs are then used as PID setpoints.

**The Code is designed such that a teammate who doesn't normally program can write and run an entire gimbal test without working with or understanding the control code. **

```cpp
ParametricPath anglePaths[] = {
    // {{pitch function, yaw function, index}, duration in seconds}
    {{ParametricFunctions::goToSeven, ParametricFunctions::goToZero, 0}, 3},   // tilt to 7 degrees
    {{ParametricFunctions::circleX,   ParametricFunctions::circleY,  1}, 10},  // trace a 7 degree circle
    {{ParametricFunctions::goToZero,  ParametricFunctions::goToZero, 2}, 3},   // return to center
    {{ParametricFunctions::goToZero,  ParametricFunctions::goToZero, ExIndex::WRAP()}, 1} // repeat
};
```

**Status:** The TVC module has passed its preliminary design review, has been tested on hardware, and is finishing tuning.

## Diagram

```mermaid
flowchart LR
    P["Path list<br/>(main sketch)"] --> S["Path selector<br/>path.cpp"]
    F["Pitch(t), Yaw(t)<br/>Functions.h"] --> S
    S -->|angle setpoints| C["PID, one per axis<br/>Actuator.cpp"]
    C -->|PWM| D["BTS7960 drivers"]
    D --> A["Linear actuators"]
    A -->|Position| K["Linkage geometry<br/>raw reading to degrees"]
    K -->|measured angle| C
```

Code loop is 25 ms (40 Hz); the main loop:

1. Determines the active path segment and how long it has been running.
2. Evaluates that segment's pitch and yaw functions to get the angle setpoints.
3. Reads each actuator's Position and converts it to a nozzle angle.
4. Runs a PID controller for each axis and sets the motor direction and PWM. Within 0.05° of the setpoint, the motor is stopped.

## Writing a test

**1. Create functions in `TVC/Functions.h`**, inside the `ParametricFunctions` namespace. Each takes time `t` in **milliseconds** since its segment started and returns an angle in **degrees**.

```cpp
// 5 degree sine wave with an 8 second period
inline float slowSine(float t) {
    return 5.0f * sin(2.0f * PI * (t / 1000.0f) / 8.0f);
}
```

**2. Add a segment to `anglePaths` in `TVC/TVC.ino`.** Durations are whole seconds.

```cpp
ParametricPath anglePaths[] = {
    {{ParametricFunctions::slowSine, ParametricFunctions::goToZero, 0}, 16},
    {{ParametricFunctions::goToZero, ParametricFunctions::goToZero, 1}, 3},
    {{ParametricFunctions::goToZero, ParametricFunctions::goToZero, ExIndex::TERM()}, 1}
};
```

**3. Define end path behavior with ExIndex:**

| Index | What happens |
|---|---|
| `0`, `1`, `2`, ... | Runs the segment for its duration |
| `ExIndex::WRAP()` | Repeats from the first segment |
| `ExIndex::TERM()` | Ends the test and stops both motors |
| `ExIndex::ERROR()` | Stops both motors; also returned for an invalid path list |

A `WRAP`, `TERM` or `ERROR` row is only a marker, so its functions and duration are ignored. A list with no marker will stop at the end. Though use of ExIndex::Term() is still encouraged.

**Tips**
- Start each segment where the last one ended to avoid a sudden jump. In the first example, `circleX` starts at 7°, right where `goToSeven` leaves off. While discontinuous parametric functions are possible, for fully predictable behavior, a fully continuous path is encouraged.
- Return to zero before `TERM()`. It stops the motors where they are and does not re-center the nozzle.
- Ensure paths do not command velocities higher than the actuators can provide. While this will not harm the actuators, the module will be unable to follow the path as defined.

## Hardware

- Arduino Uno
- Two linear actuators
- Two BTS7960 motor drivers

| Signal | Pitch | Yaw |
|---|---|---|
| RPWM | 10 | 6 |
| LPWM | 11 | 5 |
| R_EN | 12 | 4 |
| L_EN | 13 | 3 |
| Feedback | A3 | A1 |

## Build and run

Open `TVC/TVC.ino` in the Arduino IDE, select **Arduino Uno**, and upload.

> **Warning:** the actuators start moving as soon as the board powers on or resets, including when some serial monitors connect. Keep hands clear and have a way to cut motor power.

### Before running

1. **Calibrate.** Level the nozzle and verify `NEUTRAL_RAW`. Check `RETRACTED_RAW` and `EXTENDED_RAW` at the ends of travel. If they do not match the code constants, there is likely an issue within the module's wiring.
2. **Check direction.** At low power, confirm that each axis moves toward its setpoint. If it drives away, swap `driveExtend` and `driveRetract`, as noted in `Actuator.cpp`. Alternatively, rewire the module.
3. **Tune.** Verify `pitchActuatorGains` and `yawActuatorGains` in `TVC.ino`.

### Reading the output

Open the serial monitor at **115200 baud**. About every 100 ms it prints one line for pitch and one for yaw:

```
setpoint, measured angle, error
```

Motor output for each axis is printed on every control cycle.

## Design decisions

| Decision | Benefit | Cost |
|---|---|---|
| **Paths are separate from control code** | Code is modular, making changes easy to implement | Less safeguards on paths are put in place, meaning the engineer needs to assess the feasibility of the path themselves |
| **Setpoints are functions of time** | Smooth shapes like circles take a few lines, instead of long lists of points | The setpoints continue updating even if the nozzle is falling behind |
| **Control in degrees** | Tests are written in angles which are more easily understandable | Accuracy depends on measured dimensions and calibration |
| **One `Actuator` class for both axes** | Pins, gains and PID state stay separate for each axis | Both axes currently share one set of calibration constants |
| **Special indexes for loop and stop** | A test's ending is part of its path list and clearly defined | Each list needs a marker row that has no movement |

This parametric system is modular, meaning that normal commands can be sent to the PID in terms of setpoints. 

## Known limitations

- **No limit on commanded angles.** 
- **Yaw needs its own tuning and calibration.** It uses a proportional-only gain and pitch's calibration values.
- **No sensor fault detection.** There is no way to verify whether a position reading is accurate.

## Repository layout

| Path | Contents |
|---|---|
| `TVC/TVC.ino` | Path list, gains, pins, calibration and main loop |
| `TVC/Functions.h` | Pitch and yaw functions for tests |
| `TVC/path.h`, `path.cpp` | Path types, segment timing, looping and stopping |
| `TVC/Actuator.h`, `Actuator.cpp` | Motor control, PID and linkage geometry |
| `ActuatorTest/` | Drives one actuator back and forth to check wiring. Check its pin constants first |
| `TVC-OLD/` | Earlier single-file version, kept for reference |

## Credits

Written by [Radmehr](https://github.com/RadmehrT), split out from the team's [CPSS-TVC repository](https://github.com/CharAznable77/CPSS-TVC).

# Daruma

[![ci](https://github.com/abtinmbm/daruma/actions/workflows/ci.yml/badge.svg)](https://github.com/abtinmbm/daruma/actions/workflows/ci.yml)
[![Licence: MIT](https://img.shields.io/badge/licence-MIT-blue.svg)](LICENSE)

**A two-wheeled robot that balances itself and gets back up when you push it.** Named after the Daruma doll: fall seven times, stand up eight.

> **Status (December 28, 2026):** assembled and powered up; it hasn't balanced yet. Both motors have run in short tests with the wheels off the ground. The controller balances the simulated robot, but its firmware hasn't run on the real one. Every result on this page comes from [`results/results.csv`](results/) with its evidence, and simulated results are labelled as simulated.

<p align="center"><img src="docs/media/robot_front.jpg" width="560" alt="The assembled robot held in one hand: two clear acrylic decks on black posts, battery pack strapped on top, two silver gearmotors and large wheels with blue rims underneath"></p>
<p align="center"><em>The assembled robot on December 28, held by hand because it can't balance yet. The background was removed.</em></p>

## Progress

| Part | State |
| --- | --- |
| Simulation and controller | Done: balances in simulation, results below |
| Firmware | Written and tested on a PC; only the separate bench program has run on the robot so far |
| Chassis and wiring | Done: both decks built, wired and closed; the complete robot weighs 867.5 g |
| Power | Battery, fuse, switch and 5 V converter work: 4.99 V with no load, and the ESP32 runs from the battery |
| Encoders | Work on the robot. On the bench: 13,200 and 13,226 counts for 10 turns by hand, against 13,200 expected |
| IMU | Works on the robot. On the bench: 429 samples a second (416 nominal), none missed, tilt directions correct |
| Motors | Both run in both directions, wheels off the ground. First run together, 3 V for half a second: 734 and 668 encoder counts |
| Battery voltage under load | **Open problem:** when the motors switched from −3 V to +4 V, one reading dropped to 6.765 V and the program stopped them (limit 7.5 V). Looking for the cause |
| Stop tests, balancing | Not started |

<p align="center"><img src="docs/media/robot_back.jpg" width="560" alt="The robot from behind: fuse holder, battery pack and IMU on the top deck, breadboard and wiring between the decks, both motors underneath"></p>
<p align="center"><em>From behind: fuse, battery and IMU on top, breadboard and wiring between the decks, one motor for each wheel. The background was blurred.</em></p>

<p align="center"><img src="docs/media/robot_top.jpg" width="560" alt="The robot from above: red power switch, fuse holder, eight AA cells under two crossed straps, and the IMU board on brass posts"></p>
<p align="center"><em>From above: power switch and fuse, eight AA cells under two crossed straps, and the IMU on its brass posts.</em></p>

### The first motor test failed

The right wheel turned and the left one didn't. The motor, its driver and every breadboard connection passed a continuity check, but both control inputs of the left driver stayed at 0 V. The cause was the solder on two of the ESP32's header pins: it had stuck to the pins but not to the board, so no signal got out. The continuity checks had started at that same solder and couldn't see it. Measuring from the ESP32 module itself showed the gap, and reheating the two joints fixed it.

### During the build

<p align="center"><img src="docs/media/build_bottom_deck.jpg" width="560" alt="The bottom deck from above: ESP32-S3 on a breadboard between two motor drivers, a wheel at each end, wires not tied down yet"></p>
<p align="center"><em>The bottom deck on December 26: ESP32-S3 on the breadboard, a motor driver at each end, motors underneath.</em></p>

<p align="center"><img src="docs/media/build_top_plate_underside.jpg" width="480" alt="The top plate from below: back of the switch, two orange five-way lever connectors, the two crossed straps, and a red and a black wire from the switch to the connectors"></p>
<p align="center"><em>The top plate from below, before the drivers and the 5 V converter were connected. The two orange lever connectors share out battery plus and minus.</em></p>

## How it works

The design: an ESP32-S3 reads a 6-axis IMU (inertial measurement unit) over SPI about 400 times a second, fuses the accelerometer and gyro into a tilt angle, and drives two encoder gearmotors to keep the wheels under the centre of mass. A cascaded controller does the balancing: an outer loop turns a wheel-speed error into a lean angle, and an inner loop turns the lean error into motor voltage. A linear-quadratic regulator (LQR) designed from an identified model of the real robot will be compared against it on identical tests.

The controller is designed and tested in simulation first. The C control code that runs on the robot is compiled on the host in CI and must match the Python reference bit for bit.

## Simulation results

These are from the **simulation**, not the robot. The wheel size, the wheel mass and most part masses are measured; the motor constants, the inertias and the sensor noise are still estimates.

| Simulated test | Result |
| --- | --- |
| Start tilted by 10°, time until it stays within 1° | 0.30 s (1.08 s in the worst rotor inertia case) |
| Largest push it recovers from, as an impulse at the centre of mass | 0.44 N·s (0.32 N·s with the highest rotor inertia expected) |
| 0.3 N·s push, time until it stays within 1° again | 1.76 s |
| Standing still, average (RMS) tilt | 0.20° |
| Falls in 25 test cases with wrong masses, motor constants, battery voltage or IMU angle | 0 |
| The same 25 cases at the IMU's real sample rate, 3% faster than the firmware assumes | 0 falls |

<p align="center"><img src="results/figures/sim_pid_response.png" width="640" alt="Simulated tilt, position and motor voltage over four seconds: a 10 degree start on the left, a 0.3 newton-second push on the right"></p>
<p align="center"><em>Simulated response: a start at 10° (left) and a 0.3 N·s push (right).</em></p>

The rotor inertia is still a guess and changes the push result a lot, so it will be measured on the real motors. An earlier model, with larger wheels, no rotor inertia and other gains, recovered from 1.01 N·s: the newer figure is lower because the model is closer to the real robot. The simulation leaves out wheel slip, turning and gearbox play.

## Repository

| Folder | What's in it |
| --- | --- |
| [`sim/`](sim/) | Physics model, controllers, simulation, analysis tools (Python) |
| [`firmware/`](firmware/) | ESP-IDF firmware (C, FreeRTOS); `components/` hold host-testable control code |
| [`dashboard/`](dashboard/) | Web Bluetooth page for live telemetry and tuning (stretch goal; v1 uses USB serial) |
| [`cad/`](cad/) | Chassis plates as code, exported to DXF for laser cutting |
| [`docs/`](docs/) | Bill of materials, wiring, design notes |
| [`results/`](results/) | Every measured number, with its raw evidence |

## Run the checks

```
cd sim
uv sync
uv run pytest -q
```

The C tests need `gcc` on the PATH. The firmware builds with ESP-IDF v6.1 (`idf.py build` in `firmware/`).

## Hardware

| Part | Choice |
| --- | --- |
| Controller | ESP32-S3 (N16R8) on a breadboard |
| IMU | Adafruit LSM6DSOX, 6-axis, over SPI |
| Motors | Two JGB37-520 12 V gearmotors with Hall encoders, 30:1 |
| Drivers | Two Adafruit DRV8871, one per motor |
| Power | 8 × AA NiMH through a fuse and a switch; a 5 V buck converter board for the logic (replaces a Recom R-78E) |
| Chassis | Two laser-cut 1/8" acrylic plates on four M3 standoffs |

The full list with prices and sources is in [`docs/bom.md`](docs/bom.md), and every pin and wire in [`docs/wiring.md`](docs/wiring.md).

### Chassis: plates drawn as code, then laser cut

The chassis is two 124 × 70 mm acrylic plates, 35 mm apart. The motors hang on brackets under the bottom plate, which also carries the breadboard and both drivers. The top plate carries the battery pack, the fuse, the switch and the IMU.

There is no hand-drawn CAD. Every hole, slot and cutout is computed in Python ([`sim/src/daruma/chassis.py`](sim/src/daruma/chassis.py)) from dimensions measured on the parts in hand: the bracket holes come from the real motor brackets, not the listing. Tests ([`sim/tests/test_chassis.py`](sim/tests/test_chassis.py)) check the layout: parts don't overlap, holes fit their screws, enough acrylic stays between cuts, the corner posts line up between the plates, and the battery holder is boxed in by the straps. [`cad/plate.py`](cad/plate.py) then writes the DXF files for the laser cutter: red lines are cuts, blue lines are engraving. The engraved outlines show where each part goes, so it goes back in the same place.

<p align="center"><img src="docs/media/plates_v2.png" width="520" alt="Laser-cut drawing of the two plates: top plate above, bottom plate below; red cut lines, blue engraved outlines"></p>
<p align="center"><em>The current drawing: top plate above, bottom plate below.</em></p>

The same dimensions feed a 3D model of the whole robot, used to check clearances before cutting. It still shows the first regulator. In the second picture the top deck is removed to show the breadboard and drivers.

<p align="center"><img src="docs/media/model_v2.png" width="520" alt="3D model of the robot: two acrylic decks on black standoffs, battery pack on top, motors and wheels underneath"></p>

<p align="center"><img src="docs/media/model_v2_bottom_deck.png" width="520" alt="3D model with the top deck removed, showing the ESP32 on the breadboard and a driver at each end"></p>

**Two versions were cut:**
- **First version:** every hole, slot and engraving matched the drawing, and the plates, the bracket holes and the switch cutout fitted.
- **Second version, on the robot:**
  - two crossed straps through a second pair of slots, so the battery holder can't move in any direction but still lifts out for charging;
  - a notch in the bottom plate for each motor's cable;
  - each driver turned so its terminals face its own motor;
  - tie slots for the fuse holder, and engraved outlines for the lever connectors and the regulator.

## Firmware and simulation

- **Simulation** (`sim/`): a physics model built from the measured wheels and weighed parts, with a simulated IMU (noise and bias) and the closed loop at the real control rate. The cascaded controller is tuned there and checked across a range of motor and mass values.
- **Control code in C** (`firmware/components/control`, `fusion`): the complementary filter, the PID, the wheel-speed estimator and the full balance step. Each is compiled on the host in CI and checked against the Python reference on the same inputs.
- **Motor driver** ([`motors.c`](firmware/components/drivers/motors.c)): off at boot and until deliberately armed. A stop takes all four driver inputs low in the same instant. Late commands, and commands based on old sensor data, are refused; a watchdog stops the motors when commands stop arriving, and they cut out when the supply voltage dips. Tested on the host against fake pins, PWM and clock, and with both real motors in short bursts.
- **Encoder driver** ([`encoders.c`](firmware/components/drivers/encoders.c)): quadrature counting on the ESP32-S3's pulse counter, tested against a fake counter and with both real encoders.
- **IMU driver** ([`imu.c`](firmware/components/drivers/imu.c)): 416 samples a second over SPI, each one waking the control task by interrupt. A missing sample, a loose wire or a gyro at its limit counts as a fault. Tested against a fake sensor and with the real one on the bench.
- **Control task** ([`control_task.c`](firmware/main/control_task.c), [`robot.c`](firmware/components/control/robot.c)): once per IMU sample it reads the sensors and the battery, runs the balance step and commands the motors. Holding the button for a second and letting go arms it. A fall, a missed sample, a low battery, a blocked wheel, two wheels that disagree or wheels that race for a second turn the motors off until the next such press. On the host, this same C code balances the simulated robot.
- **Telemetry and tuning** ([`laptop.c`](firmware/main/laptop.c), [`telemetry.c`](firmware/components/control/telemetry.c)): the control task leaves a record of every period in a buffer without ever waiting, and a low-priority task on the other core sends 52 lines a second over USB. Gains can be changed from the laptop, only while the motors are off. `stop` works at any time, and nothing typed can arm the robot. A [script](sim/src/daruma/telemetry.py) turns a saved log into a CSV file.
- **Bench program** ([`firmware/bringup/`](firmware/bringup/)): a separate firmware for the first power-up. It shows the sensors and runs the motors in short bursts that end by themselves, or at any key press. The first motor tests used it.
- **Next:** the battery dip, then the firmware's stop tests on the robot, then the first balance attempt, held by hand.

## Roadmap

1. Simulation, control library and hardware bring-up
2. First balance with the cascaded controller, system identification, tuning over USB serial
3. Measurements: loop timing, push recovery, balance quality
4. LQR from the identified model, compared with the cascaded controller on the same tests
5. A custom PCB to replace the wiring

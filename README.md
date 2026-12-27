# Daruma

[![ci](https://github.com/abtinmbm/daruma/actions/workflows/ci.yml/badge.svg)](https://github.com/abtinmbm/daruma/actions/workflows/ci.yml)
[![Licence: MIT](https://img.shields.io/badge/licence-MIT-blue.svg)](LICENSE)

**A two-wheeled robot that balances itself and gets back up when you push it.** Named after the Daruma doll: fall seven times, stand up eight.

> **Status (December 26, 2026):** being assembled; it hasn't balanced yet. The bottom deck is built and wired, the top deck is partly wired. The controller balances the simulated robot, and the encoders and the IMU work on the bench. The motors haven't been powered yet. Every result on this page comes from [`results/results.csv`](results/) with its raw data, and simulated results are labelled as simulated.

<p align="center"><img src="docs/media/build_bottom_deck.jpg" width="600" alt="The bottom deck from above: ESP32-S3 on a breadboard between two motor drivers, a wheel at each end, wires not tied down yet"></p>
<p align="center"><em>The bottom deck, December 26: ESP32-S3 on the breadboard, a motor driver at each end, motors underneath. The wires aren't in their final places yet.</em></p>

## Progress

| Part | State |
| --- | --- |
| Simulation and controller | Done: balances in simulation, results below |
| Firmware | Written and tested on a PC; the control loop hasn't run on the robot |
| Chassis plates | Done: second version cut, weighed and measured |
| Bottom deck | Built and wired: motors, wheels, both drivers, breadboard, ESP32 |
| Encoders | Tested on the bench: 13,200 and 13,226 counts for 10 turns by hand, against 13,200 expected |
| IMU | Tested on the bench: 429 samples a second (416 nominal), none missed, tilt directions correct |
| Top deck | In progress: switch, fuse holder, power connectors, battery holder and IMU posts are on |
| 5 V regulator | Waiting for parts: a pin of the first one broke off during assembly, so a small buck converter board replaces it |
| First power-up, motors, balancing | Not started |

<p align="center"><img src="docs/media/build_top_plate.jpg" width="480" alt="The top plate from above: empty battery holder under two crossed straps, red rocker switch, fuse holder and two brass posts for the IMU"></p>
<p align="center"><em>The top plate, not finished: empty battery holder under its two straps, switch, fuse holder and the brass posts for the IMU.</em></p>

<p align="center"><img src="docs/media/build_top_plate_underside.jpg" width="480" alt="The top plate from below: back of the switch, two orange five-way lever connectors, the two crossed straps, and a red and a black wire from the switch to the connectors"></p>
<p align="center"><em>The same plate from below. The two orange lever connectors share out battery plus and minus; so far only the switch is wired to them. The motor drivers and the 5 V converter come next.</em></p>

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
- **Motor driver** ([`motors.c`](firmware/components/drivers/motors.c)): off at boot and until deliberately armed. A stop takes all four driver inputs low in the same instant. Late commands, and commands based on old sensor data, are refused; a watchdog stops the motors when commands stop arriving, and they cut out when the supply voltage dips. Tested on the host against fake pins, PWM and clock.
- **Encoder driver** ([`encoders.c`](firmware/components/drivers/encoders.c)): quadrature counting on the ESP32-S3's pulse counter, tested against a fake counter and with both real encoders.
- **IMU driver** ([`imu.c`](firmware/components/drivers/imu.c)): 416 samples a second over SPI, each one waking the control task by interrupt. A missing sample, a loose wire or a gyro at its limit counts as a fault. Tested against a fake sensor and with the real one on the bench.
- **Control task** ([`control_task.c`](firmware/main/control_task.c), [`robot.c`](firmware/components/control/robot.c)): once per IMU sample it reads the sensors and the battery, runs the balance step and commands the motors. Holding the button for a second and letting go arms it. A fall, a missed sample, a low battery, a blocked wheel or two wheels that disagree turn the motors off until the next such press. On the host, this same C code balances the simulated robot.
- **Telemetry and tuning** ([`laptop.c`](firmware/main/laptop.c), [`telemetry.c`](firmware/components/control/telemetry.c)): the control task leaves a record of every period in a buffer without ever waiting, and a low-priority task on the other core sends 52 lines a second over USB. Gains can be changed from the laptop, only while the motors are off. `stop` works at any time, and nothing typed can arm the robot. A [script](sim/src/daruma/telemetry.py) turns a saved log into a CSV file.
- **Bench program** ([`firmware/bringup/`](firmware/bringup/)): a separate firmware for the first power-up. It shows the sensors and runs the motors in short bursts that end by themselves, or at any key press.
- **Next:** the new regulator, closing the two decks, then a step-by-step bring-up with the wheels off the ground.

## Roadmap

1. Simulation, control library and hardware bring-up
2. First balance with the cascaded controller, system identification, tuning over USB serial
3. Measurements: loop timing, push recovery, balance quality
4. LQR from the identified model, compared with the cascaded controller on the same tests
5. A custom PCB to replace the wiring

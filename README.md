# Daruma

[![ci](https://github.com/abtinmbm/daruma/actions/workflows/ci.yml/badge.svg)](https://github.com/abtinmbm/daruma/actions/workflows/ci.yml)
[![Licence: MIT](https://img.shields.io/badge/licence-MIT-blue.svg)](LICENSE)

**A two-wheeled robot that balances itself and gets back up when you push it.** Named after the Daruma doll: fall seven times, stand up eight.

> **Status:** chassis designed and cut, robot not yet assembled. The parts have arrived and been measured, the chassis plates are laser cut, and a revised pair is ready for a re-cut. The simulation, the controller and the motor and encoder drivers are written and tested in CI. Nothing has been measured on the assembled robot yet, so this page makes no performance claims. Every number that appears here later will come from [`results/results.csv`](results/) with its raw data.

<p align="center"><img src="docs/media/model_v2.png" width="600" alt="3D model of the robot: two acrylic decks on brass standoffs, battery pack on top, motors and wheels underneath"></p>
<p align="center"><em>The design model, drawn from the measured parts. A render, not a photo: the robot is not assembled yet.</em></p>

## How it works

The design: an ESP32-S3 reads a 6-axis IMU (inertial measurement unit) over SPI about 400 times a second, fuses the accelerometer and gyro into a tilt angle, and drives two encoder gearmotors to keep the wheels under the centre of mass. A cascaded controller does the balancing: an outer loop turns a wheel-speed error into a lean angle, and an inner loop turns the lean error into motor voltage. A linear-quadratic regulator (LQR) designed from an identified model of the real robot will be compared against it on identical tests.

The controller is designed and tested in simulation first. The C control code that runs on the robot is compiled on the host in CI and must match the Python reference bit for bit.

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
| Power | 8 × AA NiMH through a fuse and a switch; a Recom R-78E 5 V regulator for the logic |
| Chassis | Two laser-cut 1/8" acrylic plates on four M3 hex standoffs |

The full list with prices and sources is in [`docs/bom.md`](docs/bom.md), and every pin and wire in [`docs/wiring.md`](docs/wiring.md).

### Chassis: plates drawn as code, then laser cut

The chassis is two 124 × 70 mm acrylic plates, 35 mm apart. The motors hang on brackets under the bottom plate, which also carries the breadboard and both drivers. The top plate carries the battery pack, the fuse, the switch and the IMU.

There is no hand-drawn CAD. Every hole, slot and cutout is computed in Python ([`sim/src/daruma/chassis.py`](sim/src/daruma/chassis.py)) from dimensions measured on the parts in hand: the bracket holes come from the real motor brackets, not the listing. Tests ([`sim/tests/test_chassis.py`](sim/tests/test_chassis.py)) check the layout: parts don't overlap, holes fit their screws, enough acrylic stays between cuts, the corner posts line up between the plates, and the battery holder is boxed in by the straps. [`cad/plate.py`](cad/plate.py) then writes the DXF files for the laser cutter: red lines are cuts, blue lines are engraving. The engraved outlines show where each part goes, so it goes back in the same place.

<p align="center"><img src="docs/media/plates_v2.png" width="520" alt="Laser-cut drawing of the two plates: top plate above, bottom plate below; red cut lines, blue engraved outlines"></p>
<p align="center"><em>The current drawing: top plate above, bottom plate below.</em></p>

The same dimensions feed a 3D model of the whole robot, used to check clearances before cutting. Below, the top deck is removed to show the breadboard and drivers.

<p align="center"><img src="docs/media/model_v2_bottom_deck.png" width="520" alt="3D model with the top deck removed, showing the ESP32 on the breadboard and a driver at each end"></p>

**Where it stands:**
- **First cut:** both plates were laser cut. Every hole, slot and engraving matched the drawing, and the fit tests passed: the plates line up, the bracket holes line up and the switch snaps into its cutout. The screw-through test waits for the M3 hardware.
- **Second version, drawn for a re-cut:**
  - two crossed straps through a second pair of slots, so the battery holder can't move in any direction but still lifts out for charging;
  - a notch in the bottom plate for each motor's cable;
  - each driver turned so its terminals face its own motor;
  - tie slots for the fuse holder, and engraved outlines for the lever connectors and the regulator.

## Firmware and simulation

- **Simulation** (`sim/`): a physics model built from the measured wheels and part masses, with a simulated IMU (noise and bias) and the closed loop at the real control rate. The cascaded controller is tuned there and checked across a range of motor and mass values.
- **Control code in C** (`firmware/components/control`, `fusion`): the complementary filter, the PID, the wheel-speed estimator and the full balance step. Each is compiled on the host in CI and checked against the Python reference on the same inputs.
- **Motor driver** ([`motors.c`](firmware/components/drivers/motors.c)): off at boot and until deliberately armed. A stop takes all four driver inputs low in the same instant. Late commands, and commands based on old sensor data, are refused; a watchdog stops the motors when commands stop arriving, and they cut out when the supply voltage dips. Tested on the host against fake pins, PWM and clock.
- **Encoder driver** ([`encoders.c`](firmware/components/drivers/encoders.c)): quadrature counting on the ESP32-S3's pulse counter, tested against a fake counter.
- **IMU driver** ([`imu.c`](firmware/components/drivers/imu.c)): 416 samples a second over SPI, each one waking the control task by interrupt. A missing sample, a loose wire or a gyro at its limit counts as a fault. Tested against a fake sensor.
- **Control task** ([`control_task.c`](firmware/main/control_task.c), [`robot.c`](firmware/components/control/robot.c)): once per IMU sample it reads the sensors and the battery, runs the balance step and commands the motors. Holding the button for a second and letting go arms it. A fall, a missed sample, a low battery, a blocked wheel or two wheels that disagree turn the motors off until the next such press. On the host, this same C code balances the simulated robot.
- **Telemetry and tuning** ([`laptop.c`](firmware/main/laptop.c), [`telemetry.c`](firmware/components/control/telemetry.c)): the control task leaves a record of every period in a buffer without ever waiting, and a low-priority task on the other core sends 52 lines a second over USB. Gains can be changed from the laptop, only while the motors are off. `stop` works at any time, and nothing typed can arm the robot. A [script](sim/src/daruma/telemetry.py) turns a saved log into a CSV file.
- **Bench program** ([`firmware/bringup/`](firmware/bringup/)): a separate firmware for the first power-up. It shows the sensors and runs the motors in short bursts that end by themselves, or at any key press.
- **Next:** assembly, then a step-by-step bring-up with the wheels off the ground.

## Roadmap

1. Simulation, control library and hardware bring-up
2. First balance with the cascaded controller, system identification, tuning over USB serial
3. Measurements: loop timing, push recovery, balance quality
4. LQR from the identified model, compared with the cascaded controller on the same tests
5. A custom PCB to replace the wiring

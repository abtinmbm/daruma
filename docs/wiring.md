# Wiring and pin map

**DRAFT.** To be confirmed against the board in hand during bring-up. This file is the single source of truth for pins; firmware must match it.

**Regulator (December 26, 2026):** the R-78E described below broke during assembly. A small fixed 5 V buck converter board has taken its place between the same points (+ block, − block, 5 V lead, breadboard GND rail). With its parts facing up and the coil end at the top, its pads are OUT− top left, OUT+ top right, IN− bottom left and IN+ bottom right. It is taped under the top plate, without the two 10 µF capacitors. The R-78E's pin order below doesn't apply to it.

## ESP32-S3-DevKitC-1 pin map

| GPIO | Signal | Connected to | Notes |
|---|---|---|---|
| 3V3 pin | IMU power | IMU VIN, and GND to GND | 3.3 V, not 5 V: the breakout's pull-ups and level shifting follow VIN |
| 12 | SPI SCK | IMU SCL/SCK | SPI2 on its own pins, 4 MHz (the sensor allows 10) |
| 11 | SPI MOSI | IMU SDA/SDI | |
| 13 | SPI MISO | IMU DO/SDO | |
| 10 | SPI CS | IMU CS | |
| 9 | IMU INT1 | IMU INT1 | 75 µs high pulse per sample, wakes the control task. Must not be pulled high: high when the sensor powers up selects another interface. The sensor has its own pull-down |
| 4 | Left encoder A | left motor encoder A | PCNT unit 0, 3.3 V |
| 5 | Left encoder B | left motor encoder B | |
| 6 | Right encoder A | right motor encoder A | PCNT unit 1, 3.3 V |
| 7 | Right encoder B | right motor encoder B | |
| 15 | M1A | left DRV8871 IN1 | left motor PWM |
| 16 | M1B | left DRV8871 IN2 | |
| 17 | M2A | right DRV8871 IN1 | right motor PWM |
| 8 | M2B | right DRV8871 IN2 | not GPIO18: it has a 60 µs high-level glitch at power-up (ESP32-S3 datasheet v2.2, Table 2-2), which could pulse the motor. GPIO8 and GPIO17 only glitch low |
| 1 | Battery sense | divider midpoint | ADC1 channel 0 |
| 21 | Timing | logic analyzer channel 0 | high while each control period is worked on |
| 14 | Arm button | button to GND | internal pull-up. Hold for 1 s and let go to arm; any press while running stops the motors |
| 48 | Status RGB LED | on-board | printed "RGB@IO48" on this board (other versions use GPIO38) |

**Never use:** strapping pins 0, 3, 45, 46; 33–37 (octal flash/PSRAM bus on N16R8; only 35–37 reach the headers); 19/20 (USB); 43/44 (UART console). Not for motor inputs: 18, 19, 20 (high-level glitches at power-up).

## Physical layout

- **Breadboard (bottom plate):**
  - The ESP32 sits in rows 2–23, USB ports at the right-wheel end, J1 (3V3 … 5V, G) toward the back.
  - Each ESP32 pin keeps one free hole: column j for J1 (back), column a for J3 (front), by the letters printed on the breadboard. Check the name printed on the board beside the hole too. Rows 27–30 are free beyond the antenna.
  - Back rails: 3V3 (+) and GND (−). Front − rail: GND, linked from a J3 G pin.
- **Driver inputs:** each IN wire lands in its own row, 27–30, back half (right IN1, right IN2, left IN1, left IN2). Each row holds the wire, a 5.1 kΩ pull-down to GND and a jumper to the GPIO.
- **Battery-sense node:** row 27, front half. It holds the 100 kΩ from the + block, the 10 kΩ and 100 nF to GND, and a jumper to GPIO1.
- **Drivers:** one in each end strip beside the breadboard. Each one's screw terminals face its own motor's cable: the right motor's encoder plug faces the front, the left one's the back, and each cable comes up through its own notch. With the terminals at the top and the parts facing you, they read OUT2, OUT1, POWER +, POWER − from left to right; on the robot that order runs from the breadboard out to the wheel on both sides. Confirm + and − with a meter against the board's VM and GND holes before wiring.
- **Under the top plate:** the two lever blocks and the regulator.

## Power

```
8×AA NiMH holder (9.6 V nominal, ~11.6 V full)
  └─ built-in 9 V-style snap (the battery plug) ─ clip lead, cut to ~50 mm
       └─ 5 A ATC fuse (on the top plate, beside the holder) ─ rocker switch (supply → load) ─ + lever block
  + lever block (Wago 221-415, under the top plate):
        ├─ left DRV8871 VM      (100 µF across VM/GND in the POWER terminal)
        ├─ right DRV8871 VM     (100 µF across VM/GND in the POWER terminal)
        ├─ R-78E5.0-0.5 IN      (on flying leads beside the blocks; 10 µF IN-GND and OUT-GND at its pins)
        │     └─ OUT ─ 5 V lead with a pull-apart jumper joint ─ DevKitC 5V pin
        └─ 100 kΩ ─ breadboard node ─┬─ 10 kΩ ─ breadboard GND
                                     └─ GPIO1 (+100 nF to GND)
  − lever block: pack −, left DRV8871 GND, right DRV8871 GND, R-78E GND, rocker lamp lead
  R-78E GND pin ─ one jumper ─ breadboard GND rail   (the only link between logic ground and the − block)
```

- **Regulator pins:** the dot on the printed face marks pin 1. Printed face toward you, pins down: IN, GND, OUT from left to right (Recom R-78E-0.5 datasheet, 9/2025, page I-3). Under the plate the printed face looks **down**, so the dot can still be read once it is mounted. Go by the dot, never by a position in a picture.
- **The breadboard never sees pack voltage.** The regulator hangs on its own leads next to the lever blocks, and the 100 kΩ goes straight into the + block, so only 5 V, 3.3 V and the ~1 V divider node reach the breadboard.
- **Fuse right after the plug.** The only unfused copper is the ~50 mm clip lead (thin, about 24–26 AWG: fine for that length). Everything after the fuse is 20 AWG or the lever blocks.
- **One ground path.** Motor current and its return run only through the 20 AWG pairs and the − block. There is no driver-to-breadboard ground wire: the driver inputs share ground with the ESP32 through the − block and the regulator's ground jumper. A loose thick ground wire can then never push motor current through a breadboard jumper.
- **One 5 V source at a time.** Espressif says to power the DevKitC from USB or from the 5V pin, never both. When USB is plugged in (flashing, tethered tuning), pull the 5 V lead apart at its jumper joint; the pack still powers the drivers and the grounds stay common. For battery-only runs, unplug USB and rejoin the lead. A reading of 4.6–4.8 V on the 5V pin from USB alone doesn't change this: it doesn't prove that either port or the regulator is protected.
- **Rocker switch:** pre-wired leads (0.5 mm², about 20 AWG). The middle lead is the switched load. Map the other two with a continuity meter before the first power-on: the supply lead goes to the fuse, the lamp lead to the − block. Swapped, the lamp stays lit; a contact pair taken to − blows the fuse.
- **Capacitors:** a fresh pack is ~11.6 V, so every capacitor on the pack side must be rated ≥ 16 V (25 V preferred). Check the sleeves. Twist each 100 µF leg around its stripped supply wire before it goes into the screw terminal.
- **Battery sense:** 11.6 V × 10 / 110 = 1.05 V at full charge, read at 6 dB attenuation (calibrated range 0–1.6 V, ESP32-S3 datasheet Table 5-6). The 100 kΩ is a 1 % part (colour bands); the 10 kΩ's tolerance isn't checked yet, and the ADC adds its own error, so calibrate it against the multimeter at two charge levels before trusting any threshold. The divider keeps GPIO1 below 1.4 V, because Espressif requires ADC pins to stay ≤ 1.4 V or > 2.0 V for the first 5 ms after start-up (ESP32-S3 hardware design guidelines, schematic checklist, ADC). The RC filter (9.1 kΩ × 100 nF ≈ 0.9 ms) is well under the 2.4 ms loop period.
- **Supply thresholds (in `battery_check.h`, read once per control period; starting values, replaced by the sag measured at bring-up):**
  - Refuse to arm when the mean of the last 2 s is below 10.0 V. After charging, be suspicious below 10.4 V at rest (the firmware doesn't check this one). A pack voltage can hide one dead cell, so check every cell on its own too.
  - Disarm and latch when the 2 s mean falls below 9.0 V while running.
  - Latch all four driver inputs low on the **first** sample below 7.5 V, on a failed reading, or above 13 V (a wrong reading: the 10 kΩ may have come off). The regulator needs 7 V, and the DRV8871 cuts out at 6.1–6.4 V, has no fault pin and restarts by itself.
  - The RC filter hides very short dips: a 1 ms dip from 10 V to 6.3 V reads as about 7.5 V. This fault limits a sagging supply; it can't catch every driver dropout. It also sees only the shared + block, not a single driver that lost its own supply wire.
  - Brownout detector at level 4 (about 2.84 V; set in `firmware/sdkconfig.defaults`, checked when `motors.c` compiles).

**Before connecting the board:** with everything unpowered, meter from the breadboard holes to the pads printed on the ESP32: the 5 V lead's hole must beep to 5V and not to any G. Then power the regulator alone, with a 330–470 Ω resistor across its output as a small load, and confirm 4.85–5.15 V (R-78E ±3 %) with the multimeter. The R-78E needs at least 7 V in.

**Charging:** cells come out and go in the charger; the robot has no charge path. Keep the eight cells as a matched set.

**USB:** use the DevKitC port labelled UART. With the current configuration the native USB port shows the log but ignores typed commands.

## Motors and encoders

- DRV8871 logic: IN1/IN2 straight from the ESP32 (3.3 V is above the 1.5 V minimum logic high; 100 kΩ internal pull-downs); driver GND common with the ESP32 GND through the − split only (no separate driver-to-breadboard ground wire, so motor return current can never take a breadboard path). Wire both motors to OUT1/OUT2 the same way: they face opposite ways, and the firmware reverses the left one (found by turning each wheel by hand with a meter on its two motor wires, 2026-12-23: clockwise seen from outside the wheel makes red positive on both, and a motor turns the same way when driven with that polarity). Check one motor at a time at bring-up, wheels raised.
- DRV8871 modes (TI SLVSCY9B, Table 1 and §7.3): IN 00 = coast, sleep after ~1 ms; 11 = brake (low-side slow decay); waking needs an input high ≥ 5 µs, then up to 50 µs before it drives. While armed, PWM between drive and brake (TI's recommended scheme, and the voltage-source behaviour the simulation models), 11 at zero command. **Motor off (disarmed or any fault) is its own operation that takes all four inputs low (00) at once: the firmware switches off the four pin outputs in one step and the pull-downs hold them low. It is never "PWM duty 0": with one input held high, zero duty on the other is full drive.** All four outputs set low before PWM starts. PWM about 20 kHz (TI allows up to 100 kHz); from the 80 MHz LEDC clock that allows at most 11-bit duty resolution. In drive/brake mode the effective drive is 1 − PWM duty: keep that mapping in a host-tested helper. Re-arming from sleep allows ≥ 5 µs high plus 50 µs before the driver drives.
- Boot safety: during reset, boot and flashing the ESP32 isn't driving IN1/IN2, and the driver's 100 kΩ pull-downs are weak. Fit a 5.1 kΩ pull-down to GND on all four IN pins (4.7–10 kΩ all work; 5.1 kΩ is what the kit has). A normal motor stop relies on them too. A multimeter check (each IN pin below 0.5 V, the DRV8871 logic-low maximum, through reset, boot and flashing, wheels off the ground) only finds a steady level: it averages over short pulses, and the driver can wake on one as short as 5 µs, so passing it doesn't prove there are none. Keep the wheels raised whenever the board is reset or flashed with the pack on.
- **A driver input wire that comes off while armed can drive that wheel at nearly full power.** Braking holds both inputs high, and the pull-down takes the loose one low. It's worst while balancing, when the commands are small. So the input wires are soldered at the driver, held down along their length and glued where they enter the breadboard. The control task also compares the two wheels (`wheel_check.c`, tested on the host, not on the robot yet): both motors always get the same voltage, so a large speed difference turns the motors off. That limits a runaway, it doesn't prevent the first jerk. A second check (`runaway_check.c`, also tested on the host only) stops the motors when the robot is faster than 0.5 m/s for a whole second, as it is when the wheels lose the ground. Until the robot has passed its restrained tests, it runs only held or tethered.
- Current limit: 30 kΩ R_lim gives I_TRIP = 64/30 ≈ 2.1 A (1.97–2.30 A over the datasheet's spread). It is a peak trip, not a continuous rating: keep the boards in open air and avoid sustained stalls.

- Wire both encoders the same way too (A to A, B to B): the firmware reverses the left count (found by turning each wheel by hand, 2026-12-23: seen from outside the wheel, clockwise is forward on the right and backward on the left). At bring-up, before any motor runs, roll the robot forward by hand and check that both counts rise: a wrong sign makes the speed loop drive the robot away.
- Encoder VCC from the board's **3.3 V** pin (the ESP32-S3 inputs are not 5 V tolerant).
- No capacitor across the motor terminals at the driver (TI connects OUT straight to the motor; a cap there adds switching loss and current spikes). If brush noise shows up in the encoder counts, add 100 nF at the motor's own tabs. Twist each motor's two wires together.
- Wire colours, checked against the encoder board's pad labels (plug pins in order M1, GND, C2, C1, VCC, M2): red = motor M1, to the driver's OUT1, white = motor M2, to OUT2 (the signs in `motors.c` assume this), black = encoder GND, blue = encoder VCC (3.3 V), yellow = C2, green = C1. Yellow (C2) is A (GPIO4 left, GPIO6 right) and green (C1) is B (GPIO5 left, GPIO7 right): the signs in `encoders.c` assume this, and swapping them reverses the count.
- The encoder board pulls its outputs up to VCC with 10 kΩ resistors, so VCC must be 3.3 V.
- Both encoders work from 3.3 V: on each, both channels switched between 0 and 3.30 V (`hw.encoder.first_motor_*` and `hw.encoder.second_motor_*` in `results/results.csv`, 2026-12-22 and 23). The seller doesn't state the supply voltage or output type, so for a replacement encoder keep A/B disconnected from the ESP32 until both channels have been measured with the encoder on 3.3 V: turn the wheel slowly, stop it at several positions, and check that **each channel shows both states**: low near 0 V, and high at least 2.6 V and no higher than the 3V3 pin (the ESP32-S3 only guarantees a high from 0.75 × its supply, 2.55 V at 3.4 V). If high is too low or floating, the output needs a pull-up resistor to 3.3 V.

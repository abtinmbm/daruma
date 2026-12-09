# Wiring and pin map

**DRAFT.** To be confirmed against the board in hand during bring-up. This file is the single source of truth for pins; firmware must match it.

## ESP32-S3-DevKitC-1 pin map

| GPIO | Signal | Connected to | Notes |
|---|---|---|---|
| 3V3 pin | IMU power | IMU VIN, and GND to GND | 3.3 V, not 5 V: the breakout's pull-ups and level shifting follow VIN |
| 12 | SPI SCK | IMU SCL/SCK | SPI2 via GPIO matrix |
| 11 | SPI MOSI | IMU SDA/SDI | |
| 13 | SPI MISO | IMU DO/SDO | |
| 10 | SPI CS | IMU CS | |
| 9 | IMU INT1 | IMU INT1 | data-ready interrupt, wakes the control task |
| 4 | Left encoder A | left motor encoder A | PCNT unit 0, 3.3 V |
| 5 | Left encoder B | left motor encoder B | |
| 6 | Right encoder A | right motor encoder A | PCNT unit 1, 3.3 V |
| 7 | Right encoder B | right motor encoder B | |
| 15 | M1A | left DRV8871 IN1 | left motor PWM |
| 16 | M1B | left DRV8871 IN2 | |
| 17 | M2A | right DRV8871 IN1 | right motor PWM |
| 8 | M2B | right DRV8871 IN2 | not GPIO18: it has a 60 µs high-level glitch at power-up (ESP32-S3 datasheet v2.2, Table 2-2), which could pulse the motor. GPIO8 and GPIO17 only glitch low |
| 1 | Battery sense | divider midpoint | ADC1 channel 0 |
| 21 | Timing | logic analyzer channel 0 | toggled every control loop |
| 14 | Arm button | button to GND | internal pull-up |
| 48 or 38 | Status RGB LED | on-board | GPIO48 on board v1.0, GPIO38 on v1.1: check the silkscreen |

**Never use:** strapping pins 0, 3, 45, 46; 33–37 (octal flash/PSRAM bus on N16R8; only 35–37 reach the headers); 19/20 (USB); 43/44 (UART console). Not for motor inputs: 18, 19, 20 (high-level glitches at power-up).

## Power

```
8×AA NiMH (9.6 V nominal, ~11.6 V full)
  └─ 5 A fuse (close to pack +) ─ toggle switch ─ distribution point
        ├─ pair (+/−) ─ left DRV8871 VM / GND      + 100 µF at the driver
        ├─ pair (+/−) ─ right DRV8871 VM / GND     + 100 µF at the driver
        ├─ pair (+/−) ─ R-78E5.0-0.5 in ─ 5 V out ─[removable lead]─ DevKitC 5V pin   (10 µF on in and out)
        └─ 100 kΩ ─┬─ 10 kΩ ─ GND
                   └─ GPIO1 (+100 nF to GND)
All grounds common, joined at the distribution point.
```

- **One 5 V source at a time.** Espressif says to power the DevKitC from USB or from the 5V pin, never both. When USB is plugged in (flashing, tethered tuning), unplug the regulator's 5 V lead; the pack still powers the drivers and the grounds stay common. For battery-only runs, unplug USB and reconnect the lead.
- **Wiring:** each driver and the regulator get their own supply/return pair from the distribution point. Motor current, including its return, never runs through the breadboard or jumpers.
- **Capacitors:** a fresh pack is ~11.6 V, so every capacitor on the pack side must be rated ≥ 16 V (25 V preferred). Check the sleeves.
- **Battery sense:** 11.6 V × 10 / 110 = 1.05 V at full charge, read at 6 dB attenuation (calibrated range 0–1.6 V, ESP32-S3 datasheet Table 5-6); calibrate against the multimeter. The divider keeps GPIO1 below 1.4 V, because Espressif requires ADC pins to stay ≤ 1.4 V or > 2.0 V for the first 5 ms after start-up (ESP32-S3 hardware design guidelines, schematic checklist, ADC). The RC filter (9.1 kΩ × 100 nF ≈ 0.9 ms) is well under the 2.4 ms loop period.

**Before connecting the board:** power the regulator alone, with a 330–470 Ω resistor across its output as a small load, and confirm 4.9–5.2 V with the multimeter. The R-78E needs at least 7 V in; the low-battery latch is set from the measured sag under load, with margin above that.

**USB:** use the DevKitC port labelled UART. With the current configuration the native USB port shows the log but ignores typed commands.

## Motors and encoders

- DRV8871 logic: IN1/IN2 straight from the ESP32 (3.3 V is above the 1.5 V minimum logic high; 100 kΩ internal pull-downs); driver GND common with the ESP32 GND. Wire both motors to OUT1/OUT2 the same way: they face opposite ways, and the firmware reverses the right one. Check one motor at a time at bring-up, wheels raised.
- DRV8871 modes (TI SLVSCY9B, Table 1 and §7.3): IN 00 = coast, sleep after ~1 ms; 11 = brake (low-side slow decay); waking needs an input high ≥ 5 µs, then up to 50 µs before it drives. While armed, PWM between drive and brake (TI's recommended scheme, and the voltage-source behaviour the simulation models), 11 at zero command. **Motor off (disarmed or any fault) is its own operation that drives all four pins low (00). It is never "PWM duty 0": with one input held high, zero duty on the other is full drive.** All four outputs set low before PWM starts. PWM about 20 kHz (TI allows up to 100 kHz); from the 80 MHz LEDC clock that allows at most 11-bit duty resolution. In drive/brake mode the effective drive is 1 − PWM duty: keep that mapping in a host-tested helper. Re-arming from sleep allows ≥ 5 µs high plus 50 µs before the driver drives.
- Boot safety: during reset, boot and flashing the ESP32 isn't driving IN1/IN2, and the driver's 100 kΩ pull-downs are weak. Fit a 5.1 kΩ pull-down to GND on all four IN pins (4.7–10 kΩ all work; 5.1 kΩ is what the kit has). A multimeter check (each IN pin below 0.5 V, the DRV8871 logic-low maximum, through reset, boot and flashing, wheels off the ground) only finds a steady level: it averages over short pulses, and the driver can wake on one as short as 5 µs, so passing it doesn't prove there are none. Keep the wheels raised whenever the board is reset or flashed with the pack on.
- Current limit: 30 kΩ R_lim gives I_TRIP = 64/30 ≈ 2.1 A (1.97–2.30 A over the datasheet's spread). It is a peak trip, not a continuous rating: keep the boards in open air and avoid sustained stalls.

- Wire both encoders the same way too (A to A, B to B): the firmware reverses the right count. At bring-up, before any motor runs, roll the robot forward by hand and check that both counts rise: a wrong sign makes the speed loop drive the robot away.
- Encoder VCC from the board's **3.3 V** pin (the ESP32-S3 inputs are not 5 V tolerant).
- A 100 nF ceramic capacitor across each motor's terminals; twist each motor's two wires together.
- Seller's wire colours (JGB37-520 listing, Amazon.ca): red/white motor power; blue encoder +, black encoder −; yellow/green encoder A/B. Confirm against the encoder board before connecting.
- Encoder supply voltage and output type aren't stated. Keep A/B disconnected from the ESP32 until both channels have been measured with the encoder on 3.3 V: turn the wheel slowly, stop it at several positions, and check on each channel that low is near 0 V and high is between 2.5 V and 3.3 V (the ESP32-S3 only guarantees a high from 0.75 × 3.3 V = 2.475 V). If high is too low or floating, the output needs a pull-up resistor to 3.3 V.

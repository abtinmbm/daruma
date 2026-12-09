# Bill of materials

Prices are CAD before tax. Stock, price and delivery date were checked on the store pages on November 24, 2026 (Amazon.ca and Digi-Key prices re-checked November 29: unchanged), for delivery to Richmond Hill, ON. Rule for every line: in stock, delivered by December 12, and a part commonly used in two-wheeled balancing robots. Two online stores (Amazon.ca, Digi-Key) plus a local hardware or auto store.

## Status (December 9, 2026)

- **Arrived:** items 1–7 (ESP32 boards, both motor kits, NiMH cells and charger, battery holder, IMU, both drivers, regulator), item 8, the switch (bought on Amazon.ca instead of locally), item 12, the wire (December 7), and item 14, the plates (cut December 9; outline and holes match the CAD).
- **Owned:** item 13, the foam tape; the capacitors are rated 50 V; the 5 A fuses (item 9), zip ties (13d) and a Velcro strap (13b, must be ≤ 20 mm wide).
- **Still to buy (local), one trip:** the fuse holder (item 9, fuses owned), items 10, 11, 11a, 13a, 13c and 16 (plate posts, bracket screws, IMU screws, flag spade connectors, Velcro squares, lever connectors), and 15 (countersink bit) unless borrowed. Sizes follow the measured parts and the two-plate layout (battery on the top plate).

## Required

### Amazon.ca (free delivery on these listings)

| # | Part | Qty | Checked Nov 24 | Notes | CAD |
|---|---|---|---|---|---|
| 1 | [DIYmall ESP32-S3-DevKitC-1 N16R8, 2-pack](https://www.amazon.ca/dp/B0BSCXHB5S) | 1 pack | "Only 1 left in stock"; ships from Amazon; delivery Dec 2 | 16 MB flash, 8 MB octal PSRAM, DevKitC-1 layout. The second board is a spare. If it sells out: [Canada Robotix #5218](https://www.canadarobotix.com/products/5218), N16R8, CA$17.99, "Only 23 left" (adds a store and its shipping) | 32.99 |
| 2 | [JGB37-520 12 V encoder gearmotor set, **333 rpm**](https://www.amazon.ca/dp/B0H9GJ3C8Z) (Xixian): motor, wheel, bracket, coupling, cable, screws | 2 | "In Stock"; ships from the seller (Fragriant); delivery Dec 2–9; returnable until Jan 31, 2027 | Select size **333RPM** (30:1). Listing: 11 PPR Hall encoder (1320 counts per wheel turn with quadrature), stall 2.3 A at 12 V, max torque 5 kg·cm. Wheel diameter isn't stated: measure on arrival. No ratings yet; if delivery slips past Dec 12: [RobotShop E-S Motor 320 rpm kit](https://ca.robotshop.com/products/e-s-motor-12v-37d-metal-gearmotor-w-11ppr-encoder-80d-wheel-kits-320rpm), CA$26.88 each | 39.98 |
| 3 | [POWEROWL 8× AA NiMH 2800 mAh + 8-bay charger](https://www.amazon.ca/dp/B07TW9T8JW) | 1 | "In Stock"; ships from Amazon; delivery Nov 28; 4.4★ (14,701) | NiMH (1.2 V), not the "1.5 V lithium" AA cells, whose built-in regulators can't supply motor current | 29.59 |
| 4 | [8× AA battery holder with lead, 2-set](https://www.amazon.ca/dp/B07WP1CYYW) | 1 | Delivery Nov 28; 4.4★ (942) | Snap lead: cut it off and solder the pack straight to the fuse holder. Second holder is a spare | 10.99 |

### Digi-Key (digikey.ca; free shipping over CA$100, otherwise the fee is shown at checkout)

| # | Part | Qty | Checked Nov 24 | Notes | CAD |
|---|---|---|---|---|---|
| 5 | [Adafruit LSM6DSOX 6-DoF IMU (#4438)](https://www.digikey.ca/en/products/detail/adafruit-industries-llc/4438/11497501) | 1 | In-Stock: 143 | Genuine Adafruit (generic LSM6DS3/LSM6DSO boards have a different pinout); headers to solder | 17.75 |
| 6 | [Adafruit DRV8871 motor driver breakout (#3190)](https://www.digikey.ca/en/products/detail/adafruit-industries-llc/3190/6138098) | **2** | In-Stock: 1,873 | One per motor. 6.5–45 V, two PWM inputs per motor (same scheme as the MDD3A). Peak current trip ~2.1 A from the fitted 30 kΩ R_lim (64/30, TI datasheet Eq. 1), under the motor's 2.3 A listed stall | 22.28 |
| 7 | [Recom R-78E5.0-0.5 5 V switching regulator](https://www.digikey.ca/en/products/detail/recom-power/R-78E5-0-1-0/2834904) (Digi-Key 945-1648-5-ND; the "1-0" in the link is Digi-Key's page slug, the part is the 0.5 A one) | 1 | In-Stock: 30,835 | Powers the ESP32 from the pack: 7–28 V in, 5 V 0.5 A out, 3-pin drop-in. Ample with Wi-Fi and Bluetooth off; 10 µF (owned) on input and output. Not the R-78E5.0-1.0: it needs 8 V minimum in (Digi-Key, Nov 29), too close to a sagging 8-cell pack | 5.58 |

### Local (Canadian Tire / Home Depot)

| # | Part | Qty | Notes | CAD |
|---|---|---|---|---|
| 8 | Illuminated 12 V DC rocker switch, 20 A, 3 spade terminals, snap-in ([Amazon.ca](https://www.amazon.ca/dp/B0CNJPVNNX)), **bought** | 1 | Main power switch, so the motors can be cut instantly. Rated 20 A at 12 V DC (needed: ≥ 6 A DC). The third terminal powers the lamp; identify the terminals with a continuity test before wiring. The panel cutout and clip range are measured for the CAD | 2.00 |
| 9 | Inline ATC/ATO blade-fuse holder + 5 A fuses | 1 holder, 3 fuses | Protects against a short: a NiMH pack can push tens of amps into a short and melt wires. 5 A is above both motors at their 2 A limits plus the electronics. Standard size, not "mini". It lies on the top plate between two zip-tie slots 18 mm apart (centre to centre), so the body should be at most ~15 mm wide; most plain inline ATC holders are 13–15 mm, but the bulky waterproof-cap ones may not fit. Two spare fuses | ~6 |
| 10 | M3 × 50 mm screws + nuts (plate spacers) | 4 (+2 spare) + 16 nuts | Hold the two plates 35 mm apart, one in each corner; nuts on both sides of each plate set the spacing. Two plates plus the gap plus a nut need about 46 mm, so M3 × 40 is too short. Per corner: head on top, a nut under the top plate, a nut set 35 mm lower for the bottom plate to rest on, and a nut under the bottom plate: 12 nuts used (16 with spares). Plain nuts for the two inner ones (a nylon-insert lock nut, nyloc, is slow to run 45 mm up the thread) and a nyloc for the bottom one so motor vibration can't loosen it. **Neater alternative:** four M3 × 35 mm female-female hex standoffs (brass or aluminium, 5.5 mm across flats) + eight M3 × 8 mm screws: the gap is exactly 35 mm and the plates come out parallel with no measuring. Same corner holes (3.4 mm), and the standoff fits 5 mm from the plate edges. Look for them at electronics shops if the hardware store has none | ~5 |
| 11 | M3 × 12 mm countersunk (flat-head, 90°) screws + nyloc nuts | 8 (+2 spare) | Head at most 6 mm across (the engraved rings are 6.3 mm). Motor brackets to the bottom plate (the kit's screws hold the motor to its bracket). Countersunk so the heads sit flush: the breadboard sits over four of them and the drivers touch the other four. Plate 3.2 mm + bracket 3.29 mm + nyloc 4 mm needs about 11.5 mm, so M3 × 10 is too short. The countersinks are drilled by hand after laser cutting | ~3 |
| 11a | M2.5 × 20 mm screws + M2.5 nuts + 10 mm unthreaded nylon spacers | 2 each (+2 spare) | Screw the IMU to the plate rigidly (the tilt estimate assumes it moves exactly with the body): board 1.6 + spacer 10 + plate 3.2 + nut 2 ≈ 17 mm, so 16 mm is too short. Adafruit's board file drills the mounting holes 2.5 mm, so M2.5 is a close fit: try one screw in the board, and use M2 if it doesn't pass. Alternative: two M2.5 × 10 mm female-female standoffs + four M2.5 × 6 mm screws | ~3 |
| 12 | 18–20 AWG stranded wire, red + black, ~1 m each, **bought** (4 ft each, December 7) | 1 | Battery → fuse → switch → both drivers and the regulator. Breadboard jumpers are too thin for motor current, and motor current must not run through the breadboard | bought |
| 13 | Double-sided foam mounting tape | 1 | Holds the drivers and regulator flat on the plate. Not for the IMU: foam lets it rock relative to the body (item 11a) | owned |
| 13a | 6.3 mm (1/4") fully insulated **flag** (90°) female spade connectors for 18–20 AWG wire (red) | 3 (+3 spare) | Connect the power wire to the switch's spade terminals. Flag type because the wire leaves sideways: straight connectors hang too far below the top plate and hit the breadboard | ~3 |
| 13b | 20 mm hook-and-loop (Velcro) strap, ~30 cm | 1 | Holds the battery holder down through the two 22 mm slots in the top plate and stops cells popping out in a fall. Removable: the holder takes cells on both faces, so it lifts out for charging | ~3 |
| 13c | Stick-on hook-and-loop (Velcro) squares or coins, ~20–25 mm | 2–4 pairs | Under the battery holder, inside its engraved outline: the strap alone holds it down but only friction stops it sliding front-to-back, the direction the robot accelerates and falls. Reusable, so the holder still lifts out to charge. Alternative: re-applied double-sided tape (works, but leaves residue and needs prying off every charge) | ~4 |
| 13d | Small zip ties, ≤ 4.8 mm wide | 4 (+ spares) | Fuse holder to the top plate through its two 2.2 × 5.5 mm slots; also cable tidying. Probably owned | ~2 |
| 14 | Laser-cut 1/8" acrylic plates, 124 × 70 mm, **cut** (December 9) | 2 | Cut from the `cad/` file at the university prototyping centre: CA$0.55 per 10 × 10 cm of 1/8" acrylic (price list checked Nov 24), so about 1–2 per plate | ~4 total |
| 15 | ½" 90° countersink bit | 1 | Countersinks the 8 bracket holes so the M3 heads sit flush (item 11). Turned by hand or at low speed in a drill. Must be 90° to match the screw heads: an ordinary 118° drill bit leaves the head standing proud. Alternatives: borrow one (or a hand deburring tool) at the prototyping centre | ~12 |
| 16 | Lever connectors (Wago 221-415, 5 ports, 24–12 AWG) | 2 (+ optional) | The "distribution point" in `docs/wiring.md`: one for + and one for −, + takes the switched supply, both drivers, the regulator and the top of the battery divider; − takes the pack return, both drivers, the regulator and the switch lamp (the divider's bottom end goes to the breadboard ground). Rated well above 5 A, no soldering, easy to rewire. Alternative: a soldered splice with heat-shrink (owned materials, cheaper, harder to change) | ~6 |

**Total:** Amazon.ca 113.55 + Digi-Key 45.61 + local about 54 (switch 2.00, wire about 5, items 9–11a, 13a–13d, 15 and 16 about 47) + plates about 4 = about CA$217 before tax, plus the Digi-Key shipping fee. Budget cap: CA$225 including shipping. To stay under it, skip what can be borrowed or is owned: the countersink bit (15, borrow at the prototyping centre), lever connectors (16, solder the splice instead) and zip ties (13d): about CA$197 without them.

## Optional / later

| Part | When to buy | Where | CAD |
|---|---|---|---|
| 24 MHz 8-channel USB logic analyzer | Only if SPI or encoder debugging stalls; loop timing is measured in firmware (timestamps in the serial log) | [Amazon.ca, HiLetgo](https://www.amazon.ca/HiLetgo-Analyzer-Device-Channel-Arduino/dp/B077LSG5P2) | 21.99 |

## Already owned and used

Multimeter, digital calipers, solder kit, electrical tape or heat-shrink, USB-C data cable (for the ESP32; a charge-only cable won't flash it), USB wall adapter (for the battery charger), half-size breadboard (mounted on the robot for v1 wiring), jumper wires (male and female), 40-pin headers, 100 µF and 10 µF electrolytic capacitors (bulk capacitance at each motor driver and at the regulator; must be rated ≥ 16 V, 25 V preferred, for a ~11.6 V fresh pack), 100 nF ceramic capacitors (across motor terminals and the battery-sense divider), resistors (100 kΩ + 10 kΩ battery divider; a 330–470 Ω one, if the kit has it, as a test load for the regulator; four 5.1 kΩ pull-downs for the motor driver inputs: the kit has no 4.7 kΩ, and 5.1 kΩ does the same job), buttons (arm/reset), LEDs, buzzer.

## Why these parts

| Choice | Instead of | Reason |
|---|---|---|
| LSM6DSOX | MPU-6050 | The MPU-6050 is not recommended for new designs and is widely cloned; the LSM6DSOX has lower noise, SPI and a data-ready interrupt. |
| LSM6DSOX (raw data) | BNO085 (on-chip fusion) | Writing the sensor fusion is part of the project. |
| JGB37-520 12 V 30:1 Hall-encoder kit | N20, steppers, gimbal BLDC, DFRobot FIT0186, Pololu 37D | The usual motor in balance-car kits: enough torque, 1320 counts per wheel turn, wheel and bracket included. Steppers lose the motor-model work; BLDC needs field-oriented control; the FIT0186 (Digi-Key) stalls at 7 A (beyond either driver), needs a 5 V encoder supply and separate wheels; Pololu 37D motors cost about twice as much. |
| 2× Adafruit DRV8871 | Cytron MDD3A, TB6612FNG, L298N | The MDD3A was on backorder at RobotShop and not carried by Canada Robotix or PiShop on Nov 24. The DRV8871 keeps the same two-PWM-per-motor wiring, and its ~2 A regulation protects gearboxes and cells; in simulation the limit left every recorded result unchanged. TB6612 (1.2 A) is too small; the L298N drops ~2 V. |
| Recom R-78E5.0-0.5 | Waveshare buck module (PiShop) | Same job from the same order as the IMU and drivers (one store fewer); genuine part with a datasheet. |
| 8× AA NiMH | 3S LiPo | Safe to charge anywhere, no balance charger; lower top speed is fine for balancing. |
| Custom acrylic plates | Balancing-robot kit | Kits weren't cheaper and their electronics would be discarded. |

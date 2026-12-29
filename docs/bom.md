# Bill of materials

Prices are CAD before tax. Stock, price and delivery date were checked on the store pages on November 24, 2026 (Amazon.ca and Digi-Key prices re-checked November 29: unchanged), for delivery to Richmond Hill, ON. Rule for every line: in stock, delivered by December 12, and a part commonly used in two-wheeled balancing robots. Two online stores (Amazon.ca, Digi-Key) plus a local hardware or auto store.

## Status (December 26, 2026)

- **Arrived:** items 1–7 (ESP32 boards, both motor kits, NiMH cells and charger, battery holder, IMU, both drivers, regulator), item 8, the switch (bought on Amazon.ca instead of locally), item 12, the wire (December 7), and item 14, the first pair of plates (cut December 9; outline and holes match the CAD).
- **Owned:** the capacitors are rated 50 V; the 5 A fuses (item 9), zip ties (13d) and one Velcro strap (13b).
- **Bought (local), December 9–10:** 6 flag spade connectors (item 13a: no longer needed, the switch came with leads), a sticky-back hook-and-loop roll (13c, spare) and Wago 221-415 lever connectors (item 16, pack of 10).
- **Re-cut (item 14b):** both plates, version 2 of the CAD (December 2026): a second pair of strap slots on the top plate, tie slots for the fuse holder, outlines for the parts under the top plate, a front cable notch on the bottom plate for the right motor. Cut from `plates_sheet_v2.dxf` and picked up December 15, at no charge.
- **Arrived, fits:** the fuse holder (item 9), measured 12.48 × 31.51 × 34.48 mm.
- **Bought December 21:** foam tape (item 13) and a second strap (13b). **Arrived December 22, trial fit passed:** items 10, 11 and 11a (plate posts, bracket screws, IMU standoffs).
- **Broken and replaced:** the regulator (item 7). Its GND pin snapped off during assembly on December 26. A pack of 8 small fixed 5 V buck converter boards replaces it ([Amazon.ca](https://www.amazon.ca/dp/B0HMKCB9KJ), listed 5 to 30 V in, 17.5 × 12.2 mm); one is on the robot and gives 4.99 V with no load (`hw.power.buck_board_output_no_load_v`), not measured under load yet. Item 7 below is the first one, as ordered.

## Required

### Amazon.ca (free delivery on these listings)

| # | Part | Qty | Checked Nov 24 | Notes | CAD |
|---|---|---|---|---|---|
| 1 | [DIYmall ESP32-S3-DevKitC-1 N16R8, 2-pack](https://www.amazon.ca/dp/B0BSCXHB5S) | 1 pack | "Only 1 left in stock"; ships from Amazon; delivery Dec 2 | 16 MB flash, 8 MB octal PSRAM, DevKitC-1 layout. The second board is a spare. If it sells out: [Canada Robotix #5218](https://www.canadarobotix.com/products/5218), N16R8, CA$17.99, "Only 23 left" (adds a store and its shipping) | 32.99 |
| 2 | [JGB37-520 12 V encoder gearmotor set, **333 rpm**](https://www.amazon.ca/dp/B0H9GJ3C8Z) (Xixian): motor, wheel, bracket, coupling, cable, screws | 2 | "In Stock"; ships from the seller (Fragriant); delivery Dec 2–9; returnable until Jan 31, 2027 | Select size **333RPM** (30:1). Listing: 11 PPR Hall encoder (1320 counts per wheel turn with quadrature), stall 2.3 A at 12 V, max torque 5 kg·cm. Wheel diameter isn't stated: measure on arrival. No ratings yet; if delivery slips past Dec 12: [RobotShop E-S Motor 320 rpm kit](https://ca.robotshop.com/products/e-s-motor-12v-37d-metal-gearmotor-w-11ppr-encoder-80d-wheel-kits-320rpm), CA$26.88 each | 39.98 |
| 3 | [POWEROWL 8× AA NiMH 2800 mAh + 8-bay charger](https://www.amazon.ca/dp/B07TW9T8JW) | 1 | "In Stock"; ships from Amazon; delivery Nov 28; 4.4★ (14,701) | NiMH (1.2 V), not the "1.5 V lithium" AA cells, whose built-in regulators can't supply motor current | 29.59 |
| 4 | [8× AA battery holder with lead, 2-set](https://www.amazon.ca/dp/B07WP1CYYW) | 1 | Delivery Nov 28; 4.4★ (942) | The 9 V-style snap built into the end wall is the battery plug: unclip it to lift the holder out for charging. The clip's lead is cut to about 50 mm and joined to the fuse holder. Second holder is a spare | 10.99 |

### Digi-Key (digikey.ca; free shipping over CA$100, otherwise the fee is shown at checkout)

| # | Part | Qty | Checked Nov 24 | Notes | CAD |
|---|---|---|---|---|---|
| 5 | [Adafruit LSM6DSOX 6-DoF IMU (#4438)](https://www.digikey.ca/en/products/detail/adafruit-industries-llc/4438/11497501) | 1 | In-Stock: 143 | Genuine Adafruit (generic LSM6DS3/LSM6DSO boards have a different pinout); headers to solder | 17.75 |
| 6 | [Adafruit DRV8871 motor driver breakout (#3190)](https://www.digikey.ca/en/products/detail/adafruit-industries-llc/3190/6138098) | **2** | In-Stock: 1,873 | One per motor. 6.5–45 V, two PWM inputs per motor (same scheme as the MDD3A). Peak current trip ~2.1 A from the fitted 30 kΩ R_lim (64/30, TI datasheet Eq. 1), under the motor's 2.3 A listed stall | 22.28 |
| 7 | [Recom R-78E5.0-0.5 5 V switching regulator](https://www.digikey.ca/en/products/detail/recom-power/R-78E5-0-1-0/2834904) (Digi-Key 945-1648-5-ND; the "1-0" in the link is Digi-Key's page slug, the part is the 0.5 A one) | 1 | In-Stock: 30,835 | **Broke during assembly, replaced (see Status).** Powers the ESP32 from the pack: 7–28 V in, 5 V 0.5 A out, 3-pin drop-in. Ample with Wi-Fi and Bluetooth off; 10 µF (owned) on input and output. Not the R-78E5.0-1.0: it needs 8 V minimum in (Digi-Key, Nov 29), too close to a sagging 8-cell pack | 5.58 |

### Local (Canadian Tire / Home Depot)

| # | Part | Qty | Notes | CAD |
|---|---|---|---|---|
| 8 | Illuminated 12 V DC rocker switch, 20 A, snap-in, pre-wired 200 mm leads ([Amazon.ca](https://www.amazon.ca/dp/B0CNJPVNNX)), **bought** | 1 | Main power switch, so the motors can be cut instantly. Rated 20 A at 12 V DC (needed: ≥ 6 A DC). Leads are 0.5 mm² (about 20 AWG): middle = switched load; map the other two (supply, lamp) with a continuity test before wiring. The cutout was filed to 19.4 × 12.2 mm for the latches | 2.00 |
| 9 | Inline ATC/ATO blade-fuse holder + 5 A fuses | 1 holder, 3 fuses | Protects against a short: a NiMH pack can push tens of amps into a short and melt wires. 5 A is above both motors at their 2 A limits plus the electronics. Standard size, not "mini". It lies along the top plate beside the battery, held by one zip tie through two slots 22.8 mm apart (centre to centre): body at most ~19 mm wide and ~36 mm long. Chosen: an 18 AWG waterproof-lid holder, 30 × 13 × 35 mm (fits; it stands ~30 mm tall, so a 150 mm zip tie) | ~6 |
| 10 | Plate posts: 4× M3 × 35 mm female-female standoffs (the ones bought are round and black, about 5 mm across) + 8× M3 × 8 mm screws | 1 set | Hold the two plates exactly 35 mm apart and parallel, one in each corner (3.4 mm holes, 5 mm from the edges). **Fallback if no standoffs:** 4× M3 × 50 mm fully threaded screws + 8 plain M3 nuts + 4 nylocs: per corner, head on top, a nut under the top plate, a nut set 35 mm lower for the bottom plate to rest on, and a nyloc under the bottom plate (two plates + gap + nut ≈ 46 mm, so M3 × 40 is too short) | ~5 |
| 11 | M3 × 14 mm pan-head screws + M3 flat washers + nyloc nuts | 8 each (+2 spare) | Motor brackets to the bottom plate (the kit's screws hold the motor to its bracket). Pan heads with washers instead of countersunk heads: a cone-shaped head wedges into thin acrylic and can crack it at the holes that carry the motor and fall loads. The heads stand about 2.9 mm proud, so the breadboard and drivers sit on foam pads (item 13) placed between them. Plate 3.2 + washer 0.5 + bracket 3.29 + nyloc 4 mm needs about 12 mm, so M3 × 12 is too short. M3 × 16 leaves under 1 mm to the gearbox, so use it only after checking. The first bottom plate's engraved rings are unused; the re-cut has none | ~4 |
| 11a | M2.5 brass male-female hex standoffs, 10 mm body + 6 mm thread, with their M2.5 screws and nuts | 2 (kit of 20) | Hold the IMU rigidly on the top plate (the tilt estimate assumes it moves exactly with the body). The thread goes down through the 3.0 mm plate hole: plate 3.05 + nut 2.5 = 5.55 mm of the 6 mm thread, about 3 mm below the plate. The board sits on the 10 mm post, held by a short screw, so its height matches the model. Brass is stiffer than the nylon spacers first planned. The board's holes measured 2.36–2.42 mm with calipers that read low on small holes, so M2.5 is the likely fit; if a screw won't pass, M2 standoffs instead | 14 |
| 12 | 18–20 AWG stranded wire, red + black, ~1 m each, **bought** (4 ft each, December 7) | 1 | Battery → fuse → switch → both drivers and the regulator. Breadboard jumpers are too thin for motor current, and motor current must not run through the breadboard | bought |
| 13 | Double-sided foam mounting tape, ~1.5 mm thick | 1 roll | Stacked into pads between the bracket screw heads: about 4.5 mm (3 layers) under the breadboard, 6 mm (4 layers) under both drivers, whose solder points stick out about 2 mm underneath. The driver pads stay off the solder points, with air under the chip. One layer holds the two lever connectors, the regulator and the fuse holder. Not for the IMU: foam lets it rock relative to the body (item 11a) | ~5 |
| 13a | 6.3 mm flag spade connectors, **bought**, not needed | 0 | The switch came with leads already fitted. Spare | bought |
| 13b | Hook-and-loop (Velcro) strap, ≤ 20 mm wide, ≥ 30 cm | 2 (1 owned) | Two straps cross over the battery holder: one through the side slots, one through the end slots, so it can't slide in any direction and cells can't pop out in a fall. Removable, so the holder lifts out for charging | ~4 |
| 13c | Stick-on hook-and-loop tape, 19 mm, **bought** (December 9) | 1 roll | No longer needed under the battery holder (both of its faces are cells; the second strap replaces it). Spare | bought |
| 13d | Small zip ties, ≤ 4.8 mm wide | 2 (+ spares) | Fuse holder to the top plate through its two 2.2 × 5.5 mm slots; also cable tidying. Owned | owned |
| 14 | Laser-cut 1/8" acrylic plates, 124 × 70 mm, **cut** (December 9) | 2 | Cut from the `cad/` file at the university prototyping centre: CA$0.55 per 10 × 10 cm of 1/8" acrylic (price list checked Nov 24), so about 1–2 per plate | ~4 total |
| 14b | Laser re-cut of both plates, version 2, **cut** (December 15) | 2 | No charge. The top plate gains the battery's second strap slots and loses the back cable notch; the bottom plate gains a front cable notch. The first pair stays as a spare and a fallback (the new top plate fits the old bottom plate) | 0 |
| 15 | Countersink bit: **dropped** | 0 | Not needed: the bracket screws are pan heads with washers (item 11) | 0 |
| 16 | Lever connectors (Wago 221-415, 5 ports, 24–12 AWG) | 2 (+ optional) | The "distribution point" in `docs/wiring.md`: one for + and one for −, + takes the switched supply, both drivers, the regulator and the top of the battery divider; − takes the pack return, both drivers, the regulator and the switch lamp (the divider's bottom end goes to the breadboard ground). Rated well above 5 A, no soldering, easy to rewire. Alternative: a soldered splice with heat-shrink (owned materials, cheaper, harder to change) | ~6 |

**Total:** Amazon.ca 113.55 + Digi-Key 45.61 + local about 45 (switch 2.00, wire about 5, items 9–11a, 13–13c and 16 about 38) + plates about 4 (first cut; the re-cut was free) = about CA$208 before tax, plus the Digi-Key shipping fee. Budget cap: CA$225 including shipping.

## Optional / later

| Part | When to buy | Where | CAD |
|---|---|---|---|
| 24 MHz 8-channel USB logic analyzer | Only if SPI or encoder debugging stalls; loop timing is measured in firmware (timestamps in the serial log) | [Amazon.ca, HiLetgo](https://www.amazon.ca/HiLetgo-Analyzer-Device-Channel-Arduino/dp/B077LSG5P2) | 21.99 |

## Already owned and used

Multimeter, digital calipers, solder kit, electrical tape or heat-shrink, USB-C data cable (for the ESP32; a charge-only cable won't flash it), USB wall adapter (for the battery charger), half-size 30-row breadboard (mounted on the robot for v1 wiring), jumper wires (male and female), 40-pin headers, 100 µF and 10 µF electrolytic capacitors (100 µF: bulk capacitance at each motor driver; 10 µF: planned for the first regulator, not used now; must be rated ≥ 16 V, 25 V preferred, for a ~11.6 V fresh pack), 100 nF ceramic capacitors (battery-sense filter; spares for the motor tabs if brush noise shows up), resistors (100 kΩ + 10 kΩ battery divider; four 5.1 kΩ pull-downs for the motor driver inputs: the kit has no 4.7 kΩ, and 5.1 kΩ does the same job), buttons (arm/reset), LEDs, buzzer.

## Why these parts

| Choice | Instead of | Reason |
|---|---|---|
| LSM6DSOX | MPU-6050 | The MPU-6050 is not recommended for new designs and is widely cloned; the LSM6DSOX has lower noise, SPI and a data-ready interrupt. |
| LSM6DSOX (raw data) | BNO085 (on-chip fusion) | Writing the sensor fusion is part of the project. |
| JGB37-520 12 V 30:1 Hall-encoder kit | N20, steppers, gimbal BLDC, DFRobot FIT0186, Pololu 37D | The usual motor in balance-car kits: enough torque, 1320 counts per wheel turn, wheel and bracket included. Steppers lose the motor-model work; BLDC needs field-oriented control; the FIT0186 (Digi-Key) stalls at 7 A (beyond either driver), needs a 5 V encoder supply and separate wheels; Pololu 37D motors cost about twice as much. |
| 2× Adafruit DRV8871 | Cytron MDD3A, TB6612FNG, L298N | The MDD3A was on backorder at RobotShop and not carried by Canada Robotix or PiShop on Nov 24. The DRV8871 keeps the same two-PWM-per-motor wiring, and its ~2 A regulation protects gearboxes and cells; in simulation the limit left every recorded result unchanged. TB6612 (1.2 A) is too small; the L298N drops ~2 V. |
| Recom R-78E5.0-0.5 (first regulator, broke) | Waveshare buck module (PiShop) | Same job from the same order as the IMU and drivers (one store fewer); genuine part with a datasheet. |
| Fixed 5 V buck board (fitted now) | The same Recom again, an adjustable board | The Recom's thin GND pin snapped under stiff 20 AWG wire. This board has holes for the wires and arrived sooner. A bumped trimmer on an adjustable board could put too much voltage on the ESP32. The cost: an unnamed chip without a datasheet. |
| 8× AA NiMH | 3S LiPo | Safe to charge anywhere, no balance charger; lower top speed is fine for balancing. |
| Custom acrylic plates | Balancing-robot kit | Kits weren't cheaper and their electronics would be discarded. |

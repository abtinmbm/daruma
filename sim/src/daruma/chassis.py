"""Chassis plates (two-plate layout, battery on top) as code, exported to DXF for laser cutting.

Frame, in mm, seen from above: x along the axle (+ = right wheel), y front-to-back (+ = front), origin at the plate
centre. Both plates are drawn from above, so engraving lands on the top face. The acrylic is clear, so outlines of
parts mounted under the top plate are engraved on its top face and read through the sheet.

Version 2 (re-cut, December 2026). Changes from the plates cut on 2026-12-09:
- top: a second pair of strap slots past the battery holder's end walls (two crossed straps hold it in every
  direction), offset to one side so the strap misses the holder's snap clip; the holder outline moved 1.6 mm forward
  so the clip on its back wall stays inside the plate edge; no back cable notch; switch cutout at the filed size;
  fuse-holder tie slots for holders up to ~20 mm wide; the arrow moved off the front strap slot.
- bottom: a front cable notch for the right motor (its encoder plug faces the front; the left one faces the back,
  through the existing back notch); drivers engraved where they really go with their terminal edge marked; no
  countersink rings (the bracket screws are pan heads with washers). Every other cut is unchanged.

Part sizes are caliper readings of the parts in hand (2026-12-05/06/10). Values that are not measured are marked
ESTIMATE. ``pending()`` lists anything that blocks cutting.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import ezdxf
from ezdxf import units

VERSION = 2

# ---- measured parts (mm) ----------------------------------------------------------------------
SHEET_T = 3.175  # 1/8" acrylic (nominal; first pair measured 3.18-3.21, second 3.03-3.05)
PLATE_W, PLATE_D = 124.0, 70.0  # across the axle (between the bracket faces) x front-to-back
GAP = 35.0  # clear height between the plates
BRACKET_BASE = (42.31, 40.34)  # along the axle x across
BRACKET_HOLE_FROM_FACE = 13.06  # bracket front (outer) face to the nearer hole centre
BRACKET_HOLE_PITCH = (24.08, 29.92)  # hole centres along the axle, across
BRACKET_HOLE_D = 3.15
BRACKET_T = 3.29
BREADBOARD = (82.29, 54.33)
DRIVER = (20.32, 24.46)  # DRV8871 board, 20.32 side (the terminal edge) along the axle
BATTERY = (62.89, 57.44)  # 8xAA holder lying flat; the 57.44 side runs along the cells, front to back (2026-12-11)
BATTERY_CLIP_PROUD = 6.68  # snap clip on the end wall: 64.12 wall-to-clip minus the 57.44 length (2026-12-11)
IMU = (25.76, 17.79)  # LSM6DSOX board, long side along the axle
IMU_HOLE_PITCH = 22.81 - 2.5  # 2 holes on one long edge: 22.81 outer edge to outer edge minus a 2.5 mm hole
SWITCH_RIM = (20.75, 14.72)
SWITCH_BODY = (18.69, 11.86)
WAGO = (29.69, 18.10, 8.13)  # Wago 221-415, measured
REGULATOR = (11.56, 9.75, 8.44)  # R-78E lying flat under the top plate: pin row along y, body height along x

# ---- design choices (mm) ----------------------------------------------------------------------
CORNER_R = 3.0
M3_CLEAR_D = 3.4  # ISO 273 medium clearance
POST_INSET = 5.0  # corner post centres from both plate edges
SWITCH_CUT = (19.4, 12.2)  # the filed cutout (only the latch ends were filed); the rim (20.75 x 14.72) covers it
SWITCH_CUT_R = 0.5
SWITCH_POS = (-46.0, 18.5)  # left end of the top plate, toward the front
IMU_POS = (48.2, 0.0)  # right end, on the front-to-back centre line
IMU_WIRE_HOLE_D = 10.0  # under the IMU board, for its wires (and the arm button's) down to the breadboard
IMU_HOLE_INSET = 2.54  # hole centre from the board's long edge: Adafruit 0.1 inch grid, not measured
IMU_HOLE_CLEAR_D = 3.0  # M2.5 (or the M2 backup) with room for the 2.36-2.5 mm board holes
BATTERY_POS = (0.0, 1.6)  # holder centre: 1.6 mm forward so the snap clip on the back wall stays inside the edge
STRAP_SLOT = (3.0, 22.0)  # side pair (x by y): one <= 20 mm Velcro strap across the holder
STRAP_SLOT_X = BATTERY[0] / 2 + 0.1 + STRAP_SLOT[0] / 2  # hugging the holder's sides
END_SLOT = (22.0, 2.5)  # end pair (x by y): the second strap, front to back over the holder; 2.5 deep keeps a
# 2.1 mm web to the front edge, which takes the hits in a fall
END_SLOT_X = -16.0  # on the left half of the end walls: the snap clip sits on the right half of the back wall
CLIP_MARK = (13.0, 22.0)  # engraved box behind the back wall where the clip sits: centre x, length along x
ZIP_SLOT = (2.2, 5.5)  # zip tie up to 4.8 mm wide, slot long side along y
FUSE_HOLDER = (18.6, 36.4)  # envelope for an inline ATC fuse holder lying along y (body <= 18 wide, <= 36 long)
FUSE_POS = (-44.7, -15.8)  # top plate, left back: the fuse can be changed without opening the robot
FUSE_TIE_X = 11.4  # tie slots either side of the holder: 20.6 mm clear between them
FUSE_TIE_Y = -17.0
POWER_HOLE_D = 7.0  # fused + (fuse-holder lead) and pack - down to the switch and the Wagos
POWER_HOLE_POS = (-46.5, 6.5)
# under the top plate, levers facing down; outside +-15.5 so they clear Dupont plugs standing beside the ESP32 pins
WAGO_POS = {"+": (29.0, 25.0), "-": (29.0, -25.0)}
REGULATOR_POS = (1.0, -19.5)  # under the top plate, beside the - Wago; pins point +x toward the Wagos
# cable notches: (centre x, width, depth, edge: -1 back / +1 front). Back: left motor cable (as cut 2026-12-09);
# front: right motor cable (its plug faces the front, at x = +10.4; confirmed 2026-12-11)
NOTCHES = {"bottom": [(0.0, 24.0, 6.0, -1), (10.0, 16.0, 6.0, 1)], "top": []}
# driver centre y on the bottom plate, and the edge its terminal blocks face (toward its own motor cable)
# right: terminals front, far enough forward that its terminal blocks miss the USB plug (UART port, y about -6.6)
DRIVER_POS = {"L": -11.0, "R": 10.7}
DRIVER_TERMINALS = {"L": -1, "R": 1}  # +1 front, -1 back
MIN_WEB = 1.5  # thinnest acrylic allowed between two cuts, or a cut and the edge

CUT_COLOR, ENGRAVE_COLOR = 1, 5  # AutoCAD colour index: red = cut through, blue = engrave

PENDING: dict[str, str] = {}


# ---- geometry -----------------------------------------------------------------------------------
@dataclass(frozen=True)
class Circle:
    x: float
    y: float
    d: float
    what: str

    def bbox(self):
        r = self.d / 2
        return (self.x - r, self.y - r, self.x + r, self.y + r)


@dataclass(frozen=True)
class RoundRect:
    """Rectangle centred at (x, y), size w (along x) by h (along y), corner radius r (r = min(w, h)/2: a slot)."""

    x: float
    y: float
    w: float
    h: float
    r: float
    what: str

    def bbox(self):
        return (self.x - self.w / 2, self.y - self.h / 2, self.x + self.w / 2, self.y + self.h / 2)


@dataclass
class Plate:
    name: str
    notches: list[tuple[float, float, float, int]]  # cable notches: centre x, width, depth, edge (-1 back, +1 front)
    cuts: list[Circle | RoundRect] = field(default_factory=list)
    engrave: list[Circle | RoundRect] = field(default_factory=list)
    arrows: list[tuple[float, float, float]] = field(default_factory=list)  # "front" arrow: tip x, tip y, size
    footprints: dict[str, RoundRect] = field(default_factory=dict)  # parts on the top face ("below": underneath)


def corner_posts() -> list[Circle]:
    hx, hy = PLATE_W / 2 - POST_INSET, PLATE_D / 2 - POST_INSET
    return [Circle(sx * hx, sy * hy, M3_CLEAR_D, "corner post M3") for sx in (-1, 1) for sy in (-1, 1)]


def bracket_holes() -> list[Circle]:
    holes = []
    for s in (-1, 1):
        face = s * PLATE_W / 2  # the bracket's outer face is flush with the plate end
        for dx in (BRACKET_HOLE_FROM_FACE, BRACKET_HOLE_FROM_FACE + BRACKET_HOLE_PITCH[0]):
            for sy in (-1, 1):
                holes.append(Circle(face - s * dx, sy * BRACKET_HOLE_PITCH[1] / 2, M3_CLEAR_D, "bracket M3"))
    return holes


def driver_x() -> float:
    """Centre of the strip between the breadboard and the plate end."""
    return (BREADBOARD[0] / 2 + PLATE_W / 2) / 2


def bottom_plate() -> Plate:
    p = Plate("bottom", NOTCHES["bottom"])
    p.cuts += corner_posts()
    p.cuts += bracket_holes()
    sx = driver_x()
    p.footprints["breadboard"] = RoundRect(0, 0, *BREADBOARD, 0, "breadboard + ESP32, on foam pads")
    for side, s in (("L", -1), ("R", 1)):
        y, t = DRIVER_POS[side], DRIVER_TERMINALS[side]
        p.footprints[f"driver {side}"] = RoundRect(s * sx, y, *DRIVER, 0, "DRV8871 on foam pads")
        # short engraved bar at the outer corner of the terminal edge, so the board goes down the right way round
        bar_x = s * (sx + DRIVER[0] / 2 - 4.0)
        p.engrave.append(RoundRect(bar_x, y + t * (DRIVER[1] / 2 - 1.5), 6.0, 1.0, 0, "terminal edge"))
    bx = PLATE_W / 2 - BRACKET_BASE[0] / 2
    p.footprints["bracket L (below)"] = RoundRect(-bx, 0, *BRACKET_BASE, 0, "under the plate")
    p.footprints["bracket R (below)"] = RoundRect(bx, 0, *BRACKET_BASE, 0, "under the plate")
    p.engrave += [p.footprints[k] for k in ("breadboard", "driver L", "driver R")]
    p.arrows.append((-20.0, PLATE_D / 2 - 1.5, 4.0))
    return p


def battery_footprint() -> RoundRect:
    return RoundRect(*BATTERY_POS, *BATTERY, 0, "8xAA holder, two crossed Velcro straps")


def end_wall_y() -> tuple[float, float]:
    """(front, back) end-wall outer faces of the battery holder."""
    return BATTERY_POS[1] + BATTERY[1] / 2, BATTERY_POS[1] - BATTERY[1] / 2


def top_plate() -> Plate:
    p = Plate("top", NOTCHES["top"])
    p.cuts += corner_posts()
    p.cuts.append(RoundRect(*SWITCH_POS, *SWITCH_CUT, SWITCH_CUT_R, "switch cutout"))
    sw, sh = STRAP_SLOT
    p.cuts += [RoundRect(sx * STRAP_SLOT_X, 0.0, sw, sh, sw / 2, "battery strap") for sx in (-1, 1)]
    ew, eh = END_SLOT
    front, back = end_wall_y()
    for y in (front + 0.1 + eh / 2, back - 0.1 - eh / 2):
        p.cuts.append(RoundRect(END_SLOT_X, y, ew, eh, eh / 2, "battery strap"))
    zw, zh = ZIP_SLOT
    p.cuts += [RoundRect(FUSE_POS[0] + s * FUSE_TIE_X, FUSE_TIE_Y, zw, zh, zw / 2, "fuse holder zip tie") for s in (-1, 1)]
    p.cuts.append(Circle(*POWER_HOLE_POS, POWER_HOLE_D, "power wires"))
    p.cuts.append(Circle(*IMU_POS, IMU_WIRE_HOLE_D, "IMU wires"))
    p.cuts += imu_holes()
    p.footprints["battery"] = battery_footprint()
    p.footprints["fuse holder"] = RoundRect(*FUSE_POS, *FUSE_HOLDER, 0, "inline ATC fuse holder, largest that fits")
    p.footprints["IMU"] = RoundRect(*IMU_POS, *IMU, 0, "LSM6DSOX on M2.5 spacers")
    p.footprints["switch rim"] = RoundRect(*SWITCH_POS, *SWITCH_RIM, 0, "rocker switch rim")
    cx, cl = CLIP_MARK
    p.engrave.append(RoundRect(cx, back - BATTERY_CLIP_PROUD / 2, cl, BATTERY_CLIP_PROUD - 1.0, 0, "snap clip here"))
    for k, (x, y) in WAGO_POS.items():
        p.footprints[f"Wago {k} (below)"] = RoundRect(x, y, WAGO[0], WAGO[1], 0, "Wago 221-415 under the plate")
    p.footprints["regulator (below)"] = RoundRect(*REGULATOR_POS, REGULATOR[1], REGULATOR[0], 0, "R-78E under the plate")
    p.engrave += [p.footprints[k] for k in ("battery", "IMU", "Wago + (below)", "Wago - (below)", "regulator (below)")]
    p.arrows.append((5.0, PLATE_D / 2 - 0.8, 3.0))  # between the front strap slot and the + Wago outline
    return p


def imu_holes() -> list[Circle]:
    """The board's two holes, both on its back long edge."""
    y = IMU_POS[1] - (IMU[1] / 2 - IMU_HOLE_INSET)
    return [Circle(IMU_POS[0] + s * IMU_HOLE_PITCH / 2, y, IMU_HOLE_CLEAR_D, "IMU M2.5") for s in (-1, 1)]


def plates() -> list[Plate]:
    return [bottom_plate(), top_plate()]


def pending() -> dict[str, str]:
    """Unmeasured items that block cutting."""
    return dict(PENDING)


def screw_lengths() -> dict[str, tuple[float, float]]:
    """(length needed, length chosen) in mm."""
    nyloc, past, washer = 4.0, 1.0, 0.5
    return {
        # pan head + washer on top, plate + bracket base, nyloc under the bracket, a thread or two past it
        "bracket M3 pan head": (SHEET_T + washer + BRACKET_T + nyloc + past, 14.0),
        # plate, then at least 4.5 mm (1.5 x d) of thread into the standoff
        "post M3 into a 35 mm standoff": (SHEET_T + 4.5, 8.0),
        # fallback without standoffs: through both plates and the gap, nyloc under the bottom plate
        "post M3 x 50 fallback": (2 * SHEET_T + GAP + nyloc + past, 50.0),
    }


# ---- clearances (used by the tests) -------------------------------------------------------------
def gap(a: Circle | RoundRect, b: Circle | RoundRect) -> float:
    """Smallest distance between two cut shapes (corner radii ignored, so rectangles are slightly pessimistic)."""
    if isinstance(a, Circle) and isinstance(b, Circle):
        return math.hypot(a.x - b.x, a.y - b.y) - (a.d + b.d) / 2
    if isinstance(a, Circle):
        a, b = b, a
    ax0, ay0, ax1, ay1 = a.bbox()
    if isinstance(b, Circle):
        dx = max(ax0 - b.x, 0, b.x - ax1)
        dy = max(ay0 - b.y, 0, b.y - ay1)
        return math.hypot(dx, dy) - b.d / 2
    bx0, by0, bx1, by1 = b.bbox()
    dx = max(ax0 - bx1, bx0 - ax1, 0)
    dy = max(ay0 - by1, by0 - ay1, 0)
    if dx == 0 and dy == 0:
        return -min(ax1 - bx0, bx1 - ax0, ay1 - by0, by1 - ay0)
    return math.hypot(dx, dy)


def notch_boxes(notches: list[tuple[float, float, float, int]]) -> list[RoundRect]:
    return [RoundRect(x, e * (PLATE_D / 2 - d / 2), w, d, 0, "notch") for x, w, d, e in notches]


def edge_web(shape: Circle | RoundRect, notches: list[tuple[float, float, float, int]]) -> float:
    """Distance from a cut to the plate outline, including the cable notches."""
    x0, y0, x1, y1 = shape.bbox()
    hx, hy = PLATE_W / 2, PLATE_D / 2
    web = min(x0 + hx, hx - x1, y0 + hy, hy - y1)
    return min([web] + [gap(shape, b) for b in notch_boxes(notches)])


# ---- DXF ----------------------------------------------------------------------------------------
_COLOR = {"CUT": CUT_COLOR, "ENGRAVE": ENGRAVE_COLOR}  # set on every entity too, not only by layer
_Q = math.tan(math.radians(90) / 4)  # bulge of a 90 degree counter-clockwise arc (negative: clockwise)
NOTCH_R = 1.0  # inside corners of the cable notches are rounded: sharp ones start cracks


def outline_points(notches: list[tuple[float, float, float, int]]) -> list[tuple[float, float, float]]:
    """Plate outline, counter-clockwise, as (x, y, bulge) with rounded corners and the cable notches."""
    hx, hy, r = PLATE_W / 2, PLATE_D / 2, CORNER_R
    pts = [(-hx + r, -hy, 0)]
    f = NOTCH_R
    for x, w, d, _ in sorted((n for n in notches if n[3] < 0), key=lambda n: n[0]):  # back edge, left to right
        x0, x1, yb = x - w / 2, x + w / 2, -hy + d
        pts += [(x0, -hy, 0), (x0, yb - f, -_Q), (x0 + f, yb, 0), (x1 - f, yb, -_Q), (x1, yb - f, 0), (x1, -hy, 0)]
    pts += [(hx - r, -hy, _Q), (hx, -hy + r, 0), (hx, hy - r, _Q), (hx - r, hy, 0)]
    for x, w, d, _ in sorted((n for n in notches if n[3] > 0), key=lambda n: -n[0]):  # front edge, right to left
        x0, x1, yf = x - w / 2, x + w / 2, hy - d
        pts += [(x1, hy, 0), (x1, yf + f, -_Q), (x1 - f, yf, 0), (x0 + f, yf, -_Q), (x0, yf + f, 0), (x0, hy, 0)]
    return pts + [(-hx + r, hy, _Q), (-hx, hy - r, 0), (-hx, -hy + r, _Q)]


def roundrect_points(s: RoundRect) -> list[tuple[float, float, float]]:
    x0, y0, x1, y1 = s.bbox()
    r = s.r
    if r <= 0:
        return [(x0, y0, 0), (x1, y0, 0), (x1, y1, 0), (x0, y1, 0)]
    return [
        (x0 + r, y0, 0),
        (x1 - r, y0, _Q),
        (x1, y0 + r, 0),
        (x1, y1 - r, _Q),
        (x1 - r, y1, 0),
        (x0 + r, y1, _Q),
        (x0, y1 - r, 0),
        (x0, y0 + r, _Q),
    ]


def _add(msp, shape: Circle | RoundRect, layer: str, dx: float, dy: float) -> None:
    if isinstance(shape, Circle):
        msp.add_circle((shape.x + dx, shape.y + dy), shape.d / 2, dxfattribs={"layer": layer, "color": _COLOR[layer]})
    else:
        pts = [(x + dx, y + dy, b) for x, y, b in roundrect_points(shape)]
        msp.add_lwpolyline(pts, format="xyb", close=True, dxfattribs={"layer": layer, "color": _COLOR[layer]})


def draw(msp, plate: Plate, dx: float = 0.0, dy: float = 0.0) -> None:
    pts = [(x + dx, y + dy, b) for x, y, b in outline_points(plate.notches)]
    msp.add_lwpolyline(pts, format="xyb", close=True, dxfattribs={"layer": "CUT", "color": CUT_COLOR})
    for s in plate.cuts:
        _add(msp, s, "CUT", dx, dy)
    for s in plate.engrave:
        _add(msp, s, "ENGRAVE", dx, dy)
    for ax, ay, size in plate.arrows:  # chevron pointing to the front
        tip, base = (ax + dx, ay + dy), ay + dy - size
        msp.add_lwpolyline(
            [(tip[0] - size, base), tip, (tip[0] + size, base)],
            dxfattribs={"layer": "ENGRAVE", "color": ENGRAVE_COLOR},
        )


def new_doc() -> ezdxf.document.Drawing:
    doc = ezdxf.new("R2010")
    doc.units = units.MM
    doc.header["$MEASUREMENT"] = 1
    doc.layers.add("CUT", color=CUT_COLOR)
    doc.layers.add("ENGRAVE", color=ENGRAVE_COLOR)
    return doc


def export(out_dir: Path, spacing: float = 6.0) -> list[Path]:
    """Write one DXF per plate plus both plates on one sheet (bottom plate below). Returns the paths."""
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = []
    for p in plates():
        doc = new_doc()
        draw(doc.modelspace(), p)
        path = out_dir / f"{p.name}_plate_v{VERSION}.dxf"
        doc.saveas(path)
        paths.append(path)
    doc = new_doc()
    for i, p in enumerate(plates()):
        draw(doc.modelspace(), p, dy=i * (PLATE_D + spacing))
    path = out_dir / f"plates_sheet_v{VERSION}.dxf"
    doc.saveas(path)
    paths.append(path)
    return paths

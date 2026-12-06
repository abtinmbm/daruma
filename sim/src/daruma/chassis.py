"""Chassis plates (two-plate layout, battery on top) as code, exported to DXF for laser cutting.

Frame, in mm, seen from above: x along the axle (+ = right wheel), y front-to-back (+ = front), origin at the plate
centre. Both plates are drawn from above, so engraving lands on the top face.

Part sizes are caliper readings of the parts in hand (2026-12-05/06). Values that are not measured are marked
CHECK and are listed by ``pending()``; a plate with pending items is not ready to cut.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import ezdxf
from ezdxf import units

# ---- measured parts (mm) ----------------------------------------------------------------------
SHEET_T = 3.175  # 1/8" acrylic
PLATE_W, PLATE_D = 124.0, 70.0  # across the axle (between the bracket faces) x front-to-back
GAP = 35.0  # clear height between the plates
BRACKET_BASE = (42.31, 40.34)  # along the axle x across
BRACKET_HOLE_FROM_FACE = 13.06  # bracket front (outer) face to the nearer hole centre
BRACKET_HOLE_PITCH = (24.08, 29.92)  # hole centres along the axle, across
BRACKET_HOLE_D = 3.15
BREADBOARD = (82.29, 54.33)
DRIVER = (20.32, 24.46)  # DRV8871 board, 20.32 side along the axle
BATTERY = (62.84, 57.32)  # 8xAA holder lying flat
IMU = (25.76, 17.79)  # LSM6DSOX board, long side along the axle
IMU_HOLE_PITCH = 22.81 - 2.5  # 2 holes on one long edge: 22.81 outer edge to outer edge minus a 2.5 mm hole
SWITCH_RIM = (20.75, 14.72)
SWITCH_BODY = (18.69, 11.86)

# ---- design choices (mm) ----------------------------------------------------------------------
CORNER_R = 3.0
M3_CLEAR_D = 3.4  # ISO 273 medium clearance
M25_CLEAR_D = 2.9
M3_CSK_D = 6.3  # countersink outline engraved around the bracket holes (flat-head M3 head is 5.5-6.0)
POST_INSET = 5.0  # corner post centres from both plate edges
SWITCH_CUT = (19.0, 12.2)  # body + ~0.3 mm a side; the rim (20.75 x 14.72) covers it. CHECK the snap-in fit
SWITCH_CUT_R = 0.5
SWITCH_POS = (-46.0, 18.5)  # left end of the top plate, toward the front: its lugs then miss the left driver
IMU_POS = (48.2, 0.0)  # right end, on the front-to-back centre line
IMU_WIRE_HOLE_D = 10.0  # under the IMU board, for its wires down to the breadboard
IMU_HOLE_INSET = 2.54  # hole centre from the board's long edge: Adafruit 0.1 inch grid, not measured
IMU_HOLE_CLEAR_D = 3.0  # M2.5 with room for the unmeasured inset and the 2.3-2.5 mm hole reading
STRAP_SLOT = (3.0, 22.0)  # one 20 mm Velcro strap over the battery (removable: the cells come out for charging)
STRAP_SLOT_X = BATTERY[0] / 2 + 0.1 + STRAP_SLOT[0] / 2  # hugging the battery sides
ZIP_SLOT = (2.2, 5.5)  # zip tie up to 4.8 mm wide, slot long side along y
FUSE_HOLDER = (13.0, 36.0)  # inline ATC fuse holder lying on the top plate, ESTIMATE size (not bought yet)
FUSE_POS = (-46.5, -16.0)  # top plate, left back: the fuse can be changed without opening the robot
FUSE_TIE_X = 9.0  # zip-tie slots either side of the fuse holder body
POWER_HOLE_D = 7.0  # battery leads (fused + and -) down to the switch and the drivers
POWER_HOLE_POS = (-46.5, 6.5)
CABLE_NOTCH = {"bottom": (24.0, 6.0), "top": (24.0, 5.0)}  # width x depth, centred on the back edge
MIN_WEB = 1.5  # thinnest acrylic allowed between two cuts, or a cut and the edge

CUT_COLOR, ENGRAVE_COLOR = 1, 5  # AutoCAD colour index: red = cut through, blue = engrave (CHECK with the cutter)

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
    notch: tuple[float, float]  # cable notch on the back edge: width, depth
    cuts: list[Circle | RoundRect] = field(default_factory=list)
    engrave: list[Circle | RoundRect] = field(default_factory=list)
    arrows: list[tuple[float, float]] = field(default_factory=list)  # "front" arrow tips
    footprints: dict[str, RoundRect] = field(default_factory=dict)  # parts on the top face (and brackets below)


def corner_posts() -> list[Circle]:
    hx, hy = PLATE_W / 2 - POST_INSET, PLATE_D / 2 - POST_INSET
    return [Circle(sx * hx, sy * hy, M3_CLEAR_D, "corner post M3") for sx in (-1, 1) for sy in (-1, 1)]


def bracket_holes() -> list[Circle]:
    holes = []
    for s in (-1, 1):
        face = s * PLATE_W / 2  # the bracket's outer face is flush with the plate end
        for dx in (BRACKET_HOLE_FROM_FACE, BRACKET_HOLE_FROM_FACE + BRACKET_HOLE_PITCH[0]):
            for sy in (-1, 1):
                holes.append(Circle(face - s * dx, sy * BRACKET_HOLE_PITCH[1] / 2, M3_CLEAR_D, "bracket M3 countersunk"))
    return holes


def bottom_plate() -> Plate:
    p = Plate("bottom", CABLE_NOTCH["bottom"])
    p.cuts += corner_posts()
    p.cuts += bracket_holes()
    p.engrave += [Circle(h.x, h.y, M3_CSK_D, "countersink here, top face") for h in bracket_holes()]
    strip_x = (BREADBOARD[0] / 2 + PLATE_W / 2) / 2  # centre of the strip between the breadboard and the plate end
    p.footprints["breadboard"] = RoundRect(0, 0, *BREADBOARD, 0, "breadboard + ESP32 + regulator")
    p.footprints["driver L"] = RoundRect(-strip_x, 0, *DRIVER, 0, "DRV8871, foam tape")
    p.footprints["driver R"] = RoundRect(strip_x, 0, *DRIVER, 0, "DRV8871, foam tape")
    bx = PLATE_W / 2 - BRACKET_BASE[0] / 2
    p.footprints["bracket L (below)"] = RoundRect(-bx, 0, *BRACKET_BASE, 0, "under the plate")
    p.footprints["bracket R (below)"] = RoundRect(bx, 0, *BRACKET_BASE, 0, "under the plate")
    p.engrave += [p.footprints[k] for k in ("breadboard", "driver L", "driver R")]
    p.arrows.append((0.0, PLATE_D / 2 - 1.5))
    return p


def top_plate() -> Plate:
    p = Plate("top", CABLE_NOTCH["top"])
    p.cuts += corner_posts()
    p.cuts.append(RoundRect(*SWITCH_POS, *SWITCH_CUT, SWITCH_CUT_R, "switch cutout"))
    sw, sh = STRAP_SLOT
    p.cuts += [RoundRect(sx * STRAP_SLOT_X, 0.0, sw, sh, sw / 2, "battery strap") for sx in (-1, 1)]
    zw, zh = ZIP_SLOT
    p.cuts += [RoundRect(FUSE_POS[0] + s * FUSE_TIE_X, FUSE_POS[1], zw, zh, zw / 2, "fuse holder zip tie") for s in (-1, 1)]
    p.cuts.append(Circle(*POWER_HOLE_POS, POWER_HOLE_D, "power wires"))
    p.cuts.append(Circle(*IMU_POS, IMU_WIRE_HOLE_D, "IMU wires"))
    p.cuts += imu_holes()
    p.footprints["battery"] = RoundRect(0, 0, *BATTERY, 0, "8xAA holder, Velcro strap + foam tape")
    p.footprints["fuse holder"] = RoundRect(*FUSE_POS, *FUSE_HOLDER, 0, "inline ATC fuse holder, ESTIMATE size")
    p.footprints["IMU"] = RoundRect(*IMU_POS, *IMU, 0, "LSM6DSOX on M2.5 spacers")
    p.footprints["switch rim"] = RoundRect(*SWITCH_POS, *SWITCH_RIM, 0, "rocker switch rim")
    p.engrave += [p.footprints[k] for k in ("battery", "IMU")]
    p.arrows.append((0.0, PLATE_D / 2 - 1.5))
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
    """(length needed, length chosen) in mm: grip + nyloc nut (4 mm) + 1 mm of thread past it."""
    nyloc, past = 4.0, 1.0
    return {
        "bracket M3 countersunk": (SHEET_T + 3.29 + nyloc + past, 12.0),  # plate + bracket base metal 3.29
        "corner post M3": (2 * SHEET_T + GAP + nyloc + past, 50.0),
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


def edge_web(shape: Circle | RoundRect, notch: tuple[float, float]) -> float:
    """Distance from a cut to the plate outline, including the back-edge cable notch."""
    x0, y0, x1, y1 = shape.bbox()
    hx, hy = PLATE_W / 2, PLATE_D / 2
    web = min(x0 + hx, hx - x1, y0 + hy, hy - y1)
    nw, nd = notch
    notch_box = RoundRect(0, -hy + nd / 2, nw, nd, 0, "notch")
    return min(web, gap(shape, notch_box))


# ---- DXF ----------------------------------------------------------------------------------------
_COLOR = {"CUT": CUT_COLOR, "ENGRAVE": ENGRAVE_COLOR}  # set on every entity too, not only by layer
_Q = math.tan(math.radians(90) / 4)  # bulge of a 90 degree counter-clockwise arc


def outline_points(notch: tuple[float, float]) -> list[tuple[float, float, float]]:
    """Plate outline, counter-clockwise, as (x, y, bulge) with rounded corners and the back-edge cable notch."""
    hx, hy, r = PLATE_W / 2, PLATE_D / 2, CORNER_R
    nw, nd = notch
    return [
        (-hx + r, -hy, 0),
        (-nw / 2, -hy, 0),
        (-nw / 2, -hy + nd, 0),
        (nw / 2, -hy + nd, 0),
        (nw / 2, -hy, 0),
        (hx - r, -hy, _Q),
        (hx, -hy + r, 0),
        (hx, hy - r, _Q),
        (hx - r, hy, 0),
        (-hx + r, hy, _Q),
        (-hx, hy - r, 0),
        (-hx, -hy + r, _Q),
    ]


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
    pts = [(x + dx, y + dy, b) for x, y, b in outline_points(plate.notch)]
    msp.add_lwpolyline(pts, format="xyb", close=True, dxfattribs={"layer": "CUT", "color": CUT_COLOR})
    for s in plate.cuts:
        _add(msp, s, "CUT", dx, dy)
    for s in plate.engrave:
        _add(msp, s, "ENGRAVE", dx, dy)
    for ax, ay in plate.arrows:  # chevron pointing to the front
        tip, base = (ax + dx, ay + dy), ay + dy - 4
        msp.add_lwpolyline(
            [(tip[0] - 4, base), tip, (tip[0] + 4, base)], dxfattribs={"layer": "ENGRAVE", "color": ENGRAVE_COLOR}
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
        path = out_dir / f"{p.name}_plate.dxf"
        doc.saveas(path)
        paths.append(path)
    doc = new_doc()
    for i, p in enumerate(plates()):
        draw(doc.modelspace(), p, dy=i * (PLATE_D + spacing))
    path = out_dir / "plates_sheet.dxf"
    doc.saveas(path)
    paths.append(path)
    return paths

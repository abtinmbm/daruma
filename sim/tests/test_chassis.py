"""Chassis plates: holes fit the screws and the measured parts, parts fit on the plates, cuts keep enough acrylic."""

import itertools
import math

import ezdxf
import pytest

from daruma import chassis as c


@pytest.fixture(params=["bottom", "top"])
def plate(request):
    return {"bottom": c.bottom_plate, "top": c.top_plate}[request.param]()


def test_bracket_holes_match_the_measured_bracket():
    holes = c.bracket_holes()
    assert len(holes) == 8
    for s in (-1, 1):
        side = sorted((h for h in holes if math.copysign(1, h.x) == s), key=lambda h: (abs(h.x), h.y))
        xs = sorted({round(abs(h.x), 6) for h in side})
        ys = sorted({round(h.y, 6) for h in side})
        assert xs[1] - xs[0] == pytest.approx(c.BRACKET_HOLE_PITCH[0])
        assert ys[1] - ys[0] == pytest.approx(c.BRACKET_HOLE_PITCH[1])
        assert c.PLATE_W / 2 - xs[1] == pytest.approx(c.BRACKET_HOLE_FROM_FACE)  # nearer hole from the outer face


def test_bracket_holes_sit_inside_the_bracket_base():
    p = c.bottom_plate()
    for h in c.bracket_holes():
        base = p.footprints["bracket R (below)" if h.x > 0 else "bracket L (below)"]
        x0, y0, x1, y1 = base.bbox()
        r = h.d / 2
        assert x0 + r < h.x < x1 - r and y0 + r < h.y < y1 - r


def test_hole_sizes_fit_the_screws():
    for h in c.bracket_holes() + c.corner_posts():
        assert 3.2 <= h.d <= 3.6, "M3 clearance"
    assert c.M3_CLEAR_D >= c.BRACKET_HOLE_D  # no tighter than the bracket's own holes
    assert 5.5 <= c.M3_CSK_D <= 7.0, "countersink mark around an M3 flat head"


def test_screws_are_long_enough():
    for name, (need, chosen) in c.screw_lengths().items():
        assert need <= chosen, name
        assert chosen - need < 6, f"{name}: far too long, would stick out"


def test_switch_cutout_takes_the_body_and_the_rim_covers_it():
    cut = next(s for s in c.top_plate().cuts if s.what == "switch cutout")
    assert cut.w >= c.SWITCH_BODY[0] + 0.2 and cut.h >= c.SWITCH_BODY[1] + 0.2
    assert cut.w <= c.SWITCH_RIM[0] - 1.0 and cut.h <= c.SWITCH_RIM[1] - 1.0


def test_cuts_keep_enough_acrylic_between_them_and_to_the_edge(plate):
    for a, b in itertools.combinations(plate.cuts, 2):
        assert c.gap(a, b) >= c.MIN_WEB, f"{a.what} / {b.what}: {c.gap(a, b):.2f} mm"
    for s in plate.cuts:
        assert c.edge_web(s, plate.notch) >= c.MIN_WEB, f"{s.what}: {c.edge_web(s, plate.notch):.2f} mm to the edge"


def test_parts_fit_on_the_plate_without_overlapping(plate):
    on_top = {k: v for k, v in plate.footprints.items() if "below" not in k}
    hx, hy = c.PLATE_W / 2, c.PLATE_D / 2
    for name, f in on_top.items():
        x0, y0, x1, y1 = f.bbox()
        assert -hx <= x0 and x1 <= hx and -hy <= y0 and y1 <= hy, f"{name} hangs off the plate"
    for (na, a), (nb, b) in itertools.combinations(on_top.items(), 2):
        assert c.gap(a, b) >= 0, f"{na} overlaps {nb}"


def test_parts_do_not_cover_holes_they_must_not(plate):
    """Corner posts stay clear of every part; on the top plate no part sits over a cut except the switch over its own
    cutout and the IMU (on spacers) over its wire hole. The breadboard and drivers may sit over the flush countersunk
    bracket screws."""
    allowed = {("switch rim", "switch cutout"), ("IMU", "IMU wires"), ("IMU", "IMU M2.5")}
    on_top = {k: v for k, v in plate.footprints.items() if "below" not in k}
    for (name, f), cut in itertools.product(on_top.items(), plate.cuts):
        if cut.what == "bracket M3 countersunk" or (name, cut.what) in allowed:
            continue
        need = 0.0 if (name, cut.what) == ("battery", "battery strap") else 0.5  # strap slots hug the battery sides
        assert c.gap(f, cut) >= need, f"{name} covers {cut.what}"


def test_cable_notch_clears_the_parts(plate):
    nw, nd = plate.notch
    notch = c.RoundRect(0, -c.PLATE_D / 2 + nd / 2, nw, nd, 0, "notch")
    for name, f in plate.footprints.items():
        if "below" not in name:
            assert c.gap(f, notch) >= 0.5, name


def test_corner_posts_line_up_between_the_plates():
    b = {(h.x, h.y) for h in c.bottom_plate().cuts if h.what == "corner post M3"}
    t = {(h.x, h.y) for h in c.top_plate().cuts if h.what == "corner post M3"}
    assert b == t and len(b) == 4


def test_imu_is_on_the_front_to_back_centre_line():
    assert c.IMU_POS[1] == 0.0


def test_imu_holes_sit_under_the_board_and_match_its_spacing():
    holes = c.imu_holes()
    assert len(holes) == 2
    assert abs(holes[1].x - holes[0].x) == pytest.approx(22.81 - 2.5)  # measured outer-edge span minus one hole
    f = c.top_plate().footprints["IMU"]
    x0, y0, x1, y1 = f.bbox()
    for h in holes:
        assert x0 < h.x - 1.25 and h.x + 1.25 < x1 and y0 < h.y - 1.25 and h.y + 1.25 < y1  # a 2.5 mm hole on the board
        assert 2.7 <= h.d <= 3.2, "M2.5 clearance"


def test_nothing_pending_before_cutting():
    assert c.pending() == {}


def test_dxf_export_round_trips(tmp_path):
    paths = c.export(tmp_path)
    assert [p.name for p in paths] == ["bottom_plate.dxf", "top_plate.dxf", "plates_sheet.dxf"]
    for p, plate in zip(paths[:2], c.plates(), strict=True):
        doc = ezdxf.readfile(p)
        assert doc.units == ezdxf.units.MM
        msp = doc.modelspace()
        cut = msp.query('*[layer=="CUT"]')
        outlines = [e for e in cut.query("LWPOLYLINE") if e.closed]
        assert all(e.closed for e in cut.query("LWPOLYLINE"))
        circles = cut.query("CIRCLE")
        assert len(circles) == sum(isinstance(s, c.Circle) for s in plate.cuts)
        assert len(outlines) == 1 + sum(isinstance(s, c.RoundRect) for s in plate.cuts)
        xs = [v[0] for e in outlines for v in e.get_points("xy")]
        ys = [v[1] for e in outlines for v in e.get_points("xy")]
        assert max(xs) - min(xs) == pytest.approx(c.PLATE_W)
        assert max(ys) - min(ys) == pytest.approx(c.PLATE_D)
        assert len(msp.query('*[layer=="ENGRAVE"]')) > 0
        assert all(e.dxf.color == c.CUT_COLOR for e in cut)  # red on the entity, not only by layer
        assert all(e.dxf.color == c.ENGRAVE_COLOR for e in msp.query('*[layer=="ENGRAVE"]'))
    sheet = ezdxf.readfile(paths[2]).modelspace()
    assert len(sheet.query('*[layer=="CUT"]')) == sum(
        len(ezdxf.readfile(p).modelspace().query('*[layer=="CUT"]')) for p in paths[:2]
    )

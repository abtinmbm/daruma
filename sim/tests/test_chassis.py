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


def test_screws_are_long_enough():
    for name, (need, chosen) in c.screw_lengths().items():
        assert need <= chosen, name
        assert chosen - need < 6, f"{name}: far too long, would stick out"


def test_switch_cutout_takes_the_body_and_the_rim_covers_it():
    cut = next(s for s in c.top_plate().cuts if s.what == "switch cutout")
    assert (cut.w, cut.h) == pytest.approx((19.40, 12.2))  # the filed cutout, where the switch snaps in firmly
    assert cut.w >= c.SWITCH_BODY[0] + 0.2 and cut.h >= c.SWITCH_BODY[1] + 0.2
    assert cut.w <= c.SWITCH_RIM[0] - 1.0 and cut.h <= c.SWITCH_RIM[1] - 1.0


def test_cuts_keep_enough_acrylic_between_them_and_to_the_edge(plate):
    for a, b in itertools.combinations(plate.cuts, 2):
        assert c.gap(a, b) >= c.MIN_WEB, f"{a.what} / {b.what}: {c.gap(a, b):.2f} mm"
    for s in plate.cuts:
        assert c.edge_web(s, plate.notches) >= c.MIN_WEB, f"{s.what}: {c.edge_web(s, plate.notches):.2f} mm to the edge"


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
    cutout and the IMU (on spacers) over its wire hole. The breadboard and drivers sit on foam pads over the bracket
    screw heads."""
    allowed = {("switch rim", "switch cutout"), ("IMU", "IMU wires"), ("IMU", "IMU M2.5")}
    on_top = {k: v for k, v in plate.footprints.items() if "below" not in k}
    for (name, f), cut in itertools.product(on_top.items(), plate.cuts):
        if cut.what == "bracket M3" or (name, cut.what) in allowed:
            continue
        need = 0.0 if (name, cut.what) == ("battery", "battery strap") else 0.5  # strap slots hug the battery sides
        assert c.gap(f, cut) >= need, f"{name} covers {cut.what}"


def test_cable_notches_clear_the_parts(plate):
    for notch in c.notch_boxes(plate.notches):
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
    v = c.VERSION
    assert [p.name for p in paths] == [f"bottom_plate_v{v}.dxf", f"top_plate_v{v}.dxf", f"plates_sheet_v{v}.dxf"]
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


# ---- version 2 (re-cut): battery held by two crossed straps, snap clip on the back wall --------------------------
def _slots(what="battery strap"):
    return [s for s in c.top_plate().cuts if s.what == what]


def test_two_strap_pairs_box_in_the_battery_holder():
    b = c.battery_footprint()
    x0, y0, x1, y1 = b.bbox()
    side = [s for s in _slots() if s.w < s.h]
    ends = [s for s in _slots() if s.w > s.h]
    assert len(side) == 2 and len(ends) == 2
    strap_w, strap_t = 20.0, 2.0  # a <= 20 mm Velcro strap, up to ~2 mm thick
    for s in side + ends:
        sx0, sy0, sx1, sy1 = s.bbox()
        # side slots get more play (the strap turns 90 degrees in them); end slots stay thin for the front web
        play = 0.8 if s in side else 0.5
        assert max(s.w, s.h) >= strap_w + 1.5 and min(s.w, s.h) >= strap_t + play
        assert c.gap(s, b) == pytest.approx(0.1, abs=1e-9)  # hugging the wall, outside the outline
    assert {round(math.copysign(1, s.x)) for s in side} == {-1, 1}
    assert min(s.y for s in ends) < y0 and max(s.y for s in ends) > y1  # one beyond each end wall
    assert ends[0].x == ends[1].x  # one straight strap front to back


def test_snap_clip_stays_inside_the_plate_and_clear_of_the_end_strap():
    front, back = c.end_wall_y()
    clip_face = back - c.BATTERY_CLIP_PROUD
    assert clip_face > -c.PLATE_D / 2 + 0.9, "clip overhangs the back edge"
    # holder measured 57.44 mm, clip 6.68 mm proud (2026-12-11): even 0.74 mm further back, the clip stays inside
    assert clip_face - 0.74 > -c.PLATE_D / 2
    clip_x = (c.CLIP_MARK[0] - c.CLIP_MARK[1] / 2 - 2.0, c.CLIP_MARK[0] + c.CLIP_MARK[1] / 2 + 2.0)  # +-2 mm
    end = [s for s in _slots() if s.w > s.h][0]
    strap_x1 = end.x + 10.0  # a 20 mm strap centred in its slot
    assert strap_x1 < clip_x[0] - 3.0, "end strap would run over the snap clip"
    assert clip_x[0] >= 0 and clip_x[1] <= c.BATTERY[0] / 2  # the clip is on the right half of the wall


def test_battery_stays_nearly_centred_front_to_back():
    """Dynamics check (2026-12-10): 1 mm of battery shift moves the body COM ~0.29 mm; keep it under ~1 mm."""
    assert abs(c.BATTERY_POS[1]) * 0.29 < 1.0
    assert c.BATTERY_POS[0] == 0.0


def test_top_plate_has_no_notch_and_the_bottom_has_one_per_motor_cable():
    assert c.top_plate().notches == []
    assert len(c.outline_points([])) == 8  # four straight edges and four rounded corners only
    back, front = sorted(c.bottom_plate().notches, key=lambda n: n[3])
    assert back == (0.0, 24.0, 6.0, -1)  # as cut on 2026-12-09
    # each notch passes its motor's cable: the plug sits at x = +-10.4 (encoder end, 7.8-13.1 mm from the centre)
    # (the cable, ~3.2 mm across, may lean up to 3 mm toward the centre over its ~25 mm climb)
    for (x, w, _, _e), plug_x in ((back, -10.4), (front, 10.4)):
        crossing = plug_x - math.copysign(min(3.0, abs(plug_x - x)), plug_x - x)
        assert abs(crossing - x) <= w / 2 - 1.6 - 0.5
    # and stays between the motor brackets (inner edge 19.69 mm from the centre), clear of the breadboard
    bx = c.PLATE_W / 2 - c.BRACKET_BASE[0]
    for x, w, _, _ in (back, front):
        assert -bx <= x - w / 2 and x + w / 2 <= bx
    assert len(c.outline_points(c.bottom_plate().notches)) == 8 + 2 * 6  # each notch: 2 mouth + 2 rounded corners


def test_driver_terminals_face_their_motor_cable():
    assert c.DRIVER_TERMINALS == {"L": -1, "R": 1}  # right plug faces front, left plug faces back


def test_fuse_holder_tie_slots_take_holders_up_to_20_mm_wide():
    a, b = sorted(_slots("fuse holder zip tie"), key=lambda s: s.x)
    assert (b.x - b.w / 2) - (a.x + a.w / 2) >= 20.0
    f = c.top_plate().footprints["fuse holder"]
    assert f.w >= 18.0 and f.h >= 36.0


def test_under_plate_parts_stay_clear_of_the_straps_posts_and_imu_screws():
    p = c.top_plate()
    below = {k: v for k, v in p.footprints.items() if "below" in k}
    assert len(below) == 3
    side = [s for s in _slots() if s.w < s.h]
    end = [s for s in _slots() if s.w > s.h][0]
    side_run = c.RoundRect(0, 0, 2 * c.STRAP_SLOT_X, 20.0, 0, "side strap under the plate")
    end_run = c.RoundRect(end.x, 0, 20.0, c.PLATE_D - 6, 0, "end strap under the plate")
    for name, f in below.items():
        x0, y0, x1, y1 = f.bbox()
        assert x0 > -c.PLATE_W / 2 and x1 < c.PLATE_W / 2 and y0 > -c.PLATE_D / 2 and y1 < c.PLATE_D / 2, name
        for run in (side_run, end_run):
            assert c.gap(f, run) >= 1.0, f"{name} under a strap"
        for cut in c.corner_posts() + c.imu_holes():
            assert c.gap(f, cut) >= 2.5, f"{name} on a post or IMU nut"  # nut / standoff ~2.75 mm radius
        for s in side:
            assert c.gap(f, s) >= 1.0
    for a, b in itertools.combinations(below.values(), 2):
        assert c.gap(a, b) >= 2.0


def test_drivers_sit_in_the_end_strips_clear_of_the_posts():
    p = c.bottom_plate()
    for side in ("L", "R"):
        d = p.footprints[f"driver {side}"]
        for post in c.corner_posts():
            assert c.gap(d, post) >= 3.5, "no room for the standoff and the terminal wires"
        assert c.gap(d, p.footprints["breadboard"]) >= 0.2
    # right driver: its terminal blocks (~7.5 mm deep) stay outside the ESP32 board's width (+-12.61), where the
    # USB plug (UART port, y -12.7..-0.5) overhangs the breadboard end
    r, t = p.footprints["driver R"], c.DRIVER_TERMINALS["R"]
    edge = r.y + t * r.h / 2
    zone = sorted((edge, edge - t * 7.5))
    assert zone[0] > 12.61 + 1.5 or zone[1] < -12.61 - 1.5
    # terminal pins (3.75 mm in from the terminal edge, 2 mm under the board) miss the pan heads (r 2.8) under it
    for side in ("L", "R"):
        d, t = p.footprints[f"driver {side}"], c.DRIVER_TERMINALS[side]
        pin_y = d.y + t * (d.h / 2 - 3.75)
        for h in c.bracket_holes():
            if abs(h.x - d.x) < d.w / 2:
                assert abs(pin_y - h.y) >= 2.8 + 0.8 + 0.5, side

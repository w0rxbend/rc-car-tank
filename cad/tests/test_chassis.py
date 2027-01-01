"""Chassis checks. Parts from the other modules are represented by dummies built from params only."""
import itertools
import math
import re
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

from rc_cad import chassis as c, params as p

box, cyl_x, cyl_y, cyl_z = c._box, c._cx, c._cy, c._cz
COLOURS = {"white", "charcoal", "orange", "black"}


def overlap(a, b):
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if (ba.xmin > bb.xmax or bb.xmin > ba.xmax or ba.ymin > bb.ymax or bb.ymin > ba.ymax
            or ba.zmin > bb.zmax or bb.zmin > ba.zmax):
        return 0.0
    return sum(s.Volume() for s in a.intersect(b).solids().vals())


def both(s):
    return s.union(s.mirror("XZ"))


@pytest.fixture(scope="module")
def front_ax():
    """Front chassis parts in the front axle frame."""
    return {n: c.PRINTED[n]() for n in c.FRONT_AXLE_PARTS}


@pytest.fixture(scope="module")
def rear_ax():
    """Rear chassis parts in the rear frame (with reused bumper rotated 180 deg)."""
    out = {}
    for n in c.REAR_AXLE_PARTS:
        s = c.PRINTED[n]()
        out[n] = s.rotate((0, 0, 0), (0, 0, 1), 180) if n == "bumper" else s
    return out


@pytest.fixture(scope="module")
def car():
    return {n: s for n, _, s in c.chassis()}


def clash(parts, dummy, skip=()):
    return {n: round(v, 2) for n, s in parts.items() if n not in skip and (v := overlap(s, dummy)) > 0.05}


# --- printing ----------------------------------------------------------------
@pytest.mark.parametrize("name", c.PRINTED)
def test_part_is_one_valid_printable_solid(name):
    s = c.PRINTED[name]()
    assert s.solids().size() == 1 and s.val().isValid()
    b = c.PRINT_POSE[name](s).val().BoundingBox()
    assert b.zmin == pytest.approx(0, abs=1e-3)
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT and b.zlen <= p.MAX_PRINT
    assert c.MATERIAL[name][0] in ("PETG", "TPU") and c.MATERIAL[name][1] in COLOURS and c.QTY[name] >= 1


@pytest.mark.parametrize("name,area", [
    ("front_module", 900),
    ("front_shock_deck", 1500),
    ("front_skid_plate", 1500),
    ("servo_lid", 350),
    ("bumper", 700),
    ("rear_module", 1200),
    ("rear_shock_deck", 900),
    ("rear_skid_plate", 800),
    ("rear_bumper_clip", 200),
    ("tub", 8000),
    ("shell", 200),
])
def test_flat_first_layer(name, area):
    s = c.PRINT_POSE[name](c.PRINTED[name]())
    assert overlap(s, box(-300, 300, -300, 300, 0, .2)) / .2 > area


def test_radii_come_from_params():
    """The three named radii, plus the exceptions listed beside them in params.py."""
    literal = set(re.findall(r"\.fillet\(([\d.]+)\)", Path(c.__file__).read_text()))
    assert literal <= {"2", "1.9", "1.5"}
    assert (p.R_LARGE, p.R_SMALL, p.EDGE) == (8.0, 3.0, 0.8)


# --- own parts & electronics -------------------------------------------------
def test_nothing_overlaps(car):
    bad = {(a, b): round(v, 2) for a, b in itertools.combinations(car, 2) if (v := overlap(car[a], car[b])) > 0.05}
    assert not bad


def test_electronics_inventory():
    names = {n for n, _, _ in c.electronics()}
    expected = {
        "battery", "battery_wires_front", "battery_wires_rear",
        "esp32", "driver_1", "bms", "buck_3v", "buck_5v", "capacitor", "fuse", "switch",
    }
    assert names == expected


def test_body_is_one_line():
    for st in p.BODY_STATIONS:
        assert c.body_half_width(st[0]) == pytest.approx(st[1])
    assert 51.0 <= max(c.body_half_width(x) for x in range(-80, 81)) <= 52.0
    for x in (-70, -20, 40, 65):
        t = c.tub().intersect(box(x, x + .1, -60, 60, 5, 6)).val().BoundingBox().ymax
        s = c.shell().intersect(box(x, x + .1, -60, 60, p.SHELL_BASE_Z, p.SHELL_BASE_Z + .1)).val().BoundingBox().ymax
        assert t == pytest.approx(s, abs=0.15)


def test_ground_clearance(car):
    for n, s in car.items():
        b = s.val().BoundingBox()
        assert b.zmin >= p.GROUND_Z + 20.0, (n, b.zmin, p.GROUND_Z)


# --- front keep-out volumes & captive pivots ---------------------------------
def test_arm_bays_are_empty(front_ax):
    bay = both(box(-21.99, 21.99, 15.01, 80, -20, 19.4))
    over = both(box(-21.99, 21.99, p.DECK_EDGE_Y + .01, 80, 19.4, 45))
    assert not clash(front_ax, bay.union(over), skip=("bumper",))


def test_rack_tunnel_is_empty(front_ax):
    wx, wz = p.RACK_WINDOW_X, p.RACK_WINDOW_Z
    assert not clash(front_ax, box(wx[0] + .01, wx[1] - .01, -60, 60, wz[0] + .01, wz[1] - .01), skip=("bumper",))


def test_horn_space_is_empty(front_ax):
    a = np.radians(np.linspace(135, 225, 13))
    x, y = p.SERVO_AXIS
    pts = [(x, y)] + [(x + 15.99 * float(np.cos(t)), y + 15.99 * float(np.sin(t))) for t in a]
    zone = c._xy(pts, 6.31, 17.99).union(cyl_z(x, y, 6.24, 6.31, 17.99))
    assert not clash(front_ax, zone)


def test_tires_have_room():
    # Front tires turn +-25 deg around x_car = +125 -> chassis stays inside |Y| <= 47 forward of x = +78
    # Rear tires do NOT steer (fixed |Y| >= 105 - 21 = 84) -> chassis stays well inboard of |Y| <= 65 aft of x = -78
    for n, _, s in c.chassis(False):
        b = s.val().BoundingBox()
        if b.xmax > 78:
            far = s.intersect(box(78, 300, -100, 100, -100, 100))
            if far.solids().size():
                fb = far.val().BoundingBox()
                assert max(fb.ymax, -fb.ymin) <= 47, n
        if b.xmin < -78:
            far = s.intersect(box(-300, -78, -100, 100, -100, 100))
            if far.solids().size():
                fb = far.val().BoundingBox()
                assert max(fb.ymax, -fb.ymin) <= 65, n


@pytest.mark.parametrize("deg", [-9.5, 0, 12, 20.5])
def test_journals_turn_and_are_captive(front_ax, deg):
    for (y, z) in (p.LOWER_INNER, p.UPPER_INNER):
        j = cyl_x(y, z, p.JOURNAL_D / 2, -p.JOURNAL_X[1], p.JOURNAL_X[1])
        flat = box(-30, 30, y - 5, y + 5, z - p.JOURNAL_FLAT / 2, z + p.JOURNAL_FLAT / 2).rotate((0, y, z), (1, y, z), deg)
        j = both(j.intersect(flat))
        assert not clash(front_ax, j)
        for dy, dz in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            assert clash(front_ax, both(j.intersect(box(-40, 40, 0, 60, -60, 60)).translate((0, dy, dz)))), (y, dy, dz)


@pytest.mark.parametrize("inner,outer,lo,hi", [(p.LOWER_INNER, p.LOWER_OUTER, -7.2, 14.1), (p.UPPER_INNER, p.UPPER_OUTER, -8.3, 16.6)])
def test_arm_plates_swing_clear(front_ax, inner, outer, lo, hi):
    y, z = inner
    a0 = float(np.degrees(np.arctan2(outer[1] - z, outer[0] - y)))
    for d in (lo, 0, hi):
        plate = box(-p.ARM_BASE_HALF_X, p.ARM_BASE_HALF_X, y, y + 45, z - p.ARM_T / 2, z + p.ARM_T / 2)
        plate = plate.union(box(-21.7, 21.7, y + 5, y + 45, z - p.ARM_T / 2 - .5, z + p.ARM_T / 2 + .5))
        plate = plate.union(cyl_x(y, z, p.PIVOT_BAR_R - .01, -21.7, 21.7))
        assert not clash(front_ax, both(plate.rotate((0, y, z), (1, y, z), a0 + d)))


# --- front shock -------------------------------------------------------------
def front_shock_dummies():
    (y0, z0), (yl, zl), (yu, zu) = p.LOWER_INNER, p.SHOCK_LOWER, p.SHOCK_UPPER
    for d in (-7.2, 0, 5.1, 14.1):
        a = np.radians(d)
        ly = y0 + (yl - y0) * np.cos(a) - (zl - z0) * np.sin(a)
        lz = z0 + (yl - y0) * np.sin(a) + (zl - z0) * np.cos(a)
        yield d, float(ly), float(lz), float(np.degrees(np.arctan2(ly - yu, zu - lz)))


def test_front_shock_reference_lengths():
    want = {-7.2: p.SHOCK_LEN_DROOP, 0: p.SHOCK_LEN_STATIC, 14.1: p.SHOCK_LEN_BUMP}
    for d, y, z, _ in front_shock_dummies():
        if d in want:
            assert np.hypot(p.SHOCK_UPPER[0] - y, p.SHOCK_UPPER[1] - z) == pytest.approx(want[d], abs=.3)


def test_front_shock_sweep_clears_deck(front_ax):
    yu, zu = p.SHOCK_UPPER
    m = p.GAP_MOVING - .02
    mouth = p.SHOCK_LEN_DROOP - p.SHOCK_TUBE_MOUTH
    ex, ey = p.SHOCK_ENVELOPE
    for d, y, z, tilt in front_shock_dummies():
        spring = box(-ex / 2 - m, ex / 2 + m, -ey / 2 - m, ey / 2 + m, -70, -mouth + m)
        tube = cyl_z(0, 0, p.SHOCK_TUBE_OD / 2 + m, -mouth, -9.0)
        eye = cyl_x(0, 0, p.SHOCK_EYE_D / 2, -p.SHOCK_EYE_W / 2, p.SHOCK_EYE_W / 2)
        for name, s in (("spring", spring), ("tube", tube), ("eye", eye)):
            s = s.rotate((0, 0, 0), (1, 0, 0), tilt).translate((0, yu, zu))
            assert not clash(front_ax, both(s)), (name, d)


def test_front_shock_screw_fits_and_engages(front_ax):
    deck = front_ax["front_shock_deck"]
    y, z = p.SHOCK_UPPER
    seat = -p.SHOCK_LUG_GAP / 2 - p.SHOCK_LUG_T
    for s in (1, -1):
        screw = cyl_x(s * y, z, p.M3_PILOT / 2 - .01, seat, seat + 20).union(cyl_x(s * y, z, p.M3_HEAD_D / 2, seat - p.M3_HEAD_H, seat))
        assert overlap(deck, screw) < .05
        key = cyl_x(s * y, z, 1.6, -90, seat)
        assert overlap(deck, key) < .05
        thread = cyl_x(s * y, z, 1.5, p.SHOCK_LUG_GAP / 2, seat + 20).cut(cyl_x(s * y, z, p.M3_PILOT / 2, 0, 20))
        assert overlap(deck, thread) == pytest.approx(thread.val().Volume(), rel=.02)
        assert seat + 20 - p.SHOCK_LUG_GAP / 2 >= p.M3_MIN_ENGAGE


# --- rear live-axle kinematics, pod sweep, shocks & clevises -----------------
def _rear_angle(bump):
    """Positive rotation angle (deg) around +Y about REAR_PIVOT_XZ that lifts the rear axle to z = bump."""
    px, pz = p.REAR_PIVOT_XZ
    r = p.REAR_ARM_LEN
    dz = bump - pz
    dx = -math.sqrt(r * r - dz * dz)
    phi0 = math.atan2(-pz, -px)
    phi = math.atan2(dz, dx)
    return math.degrees(phi0 - phi)


def _rear_rot(shape, bump):
    px, pz = p.REAR_PIVOT_XZ
    return shape.rotate((px, 0, pz), (px, 1, pz), _rear_angle(bump))


def _rear_pod_and_axle_dummy():
    """Conservative envelope of the entire swinging live-axle assembly (rear frame, static ride)."""
    y0, y1 = p.POD_Y
    # Worst-case 34T gear tip R = 17.8 + 1.0 clear + 2.0 wall = 20.8 mm around L & M; 14.0 mm around O
    pod = cyl_y(*p.AXLE_SHAFT_XZ, 14.0, y0, y1)
    pod = pod.union(cyl_y(*p.LAYSHAFT_XZ, 20.8, y0, y1))
    pod = pod.union(cyl_y(*p.MOTOR_SHAFT_XZ, 20.8, y0, y1))
    # 1218 motor body pocket tilted MOTOR_TILT_DEG
    mx, mz = p.MOTOR_SHAFT_XZ
    mt = p.MOTOR_TILT_DEG
    mot = box(-p.MOTOR_1218_SHAFT_INSET - 2.0, p.MOTOR_1218_GB_L - p.MOTOR_1218_SHAFT_INSET + p.MOTOR_1218_CAN_L + p.MOTOR_1218_WIRE_L + 1.5,
              p.MOTOR_BODY_Y[0] - 2.0, p.MOTOR_BODY_Y[1] + 2.0,
              -p.MOTOR_1218_W / 2 - 2.0, p.MOTOR_1218_W / 2 + 2.0)
    mot = mot.rotate((0, 0, 0), (0, 1, 0), -mt).translate((mx, 0, mz))
    pod = pod.union(mot)
    # Live-axle tube (OD 18 + GAP_MOVING) spanning |Y| = 16.5..99.0
    tube = both(cyl_y(0, 0, p.REAR_AXLE_TUBE_OD / 2 + p.GAP_MOVING - .02, p.POD_FLANGE_Y, p.REAR_BUSH_Y[1]))
    # Trailing arm beams (REAR_ARM_W = 8.0 at |Y| = 50.0) from pivot (48, -4) to axle (0, 0)
    px, pz = p.REAR_PIVOT_XZ
    ang = math.degrees(math.atan2(-pz, -px))
    arm_y0, arm_y1 = p.REAR_ARM_Y - p.REAR_ARM_W / 2, p.REAR_ARM_Y + p.REAR_ARM_W / 2
    arm = box(0, p.REAR_ARM_LEN, arm_y0, arm_y1, -5.0, 5.0).rotate((0, 0, 0), (0, 1, 0), -ang).translate((px, 0, pz))
    arm = arm.union(cyl_y(px, pz, 6.0, arm_y0, arm_y1))
    return pod.union(tube).union(both(arm))


@pytest.mark.parametrize("bump", [-p.REAR_TRAVEL_DROOP, 0.0, 7.0, p.REAR_TRAVEL_BUMP])
def test_rear_pod_and_axle_sweep_clear(rear_ax, bump):
    parts = dict(rear_ax, tub=c.tub().translate((-p.REAR_AXLE_X, 0, 0)))
    swept = _rear_rot(_rear_pod_and_axle_dummy(), bump)
    assert not clash(parts, swept), bump


def rear_shock_dummies():
    px, pz = p.REAR_PIVOT_XZ
    ux, uy, uz = p.REAR_SHOCK_UPPER
    for bump in (-p.REAR_TRAVEL_DROOP, 0.0, 7.0, p.REAR_TRAVEL_BUMP):
        a = math.radians(_rear_angle(bump))
        rx, rz = p.REAR_SHOCK_LOWER[0] - px, p.REAR_SHOCK_LOWER[2] - pz
        lx = px + rx * math.cos(a) + rz * math.sin(a)
        lz = pz - rx * math.sin(a) + rz * math.cos(a)
        # Rotation around +Y that tilts -Z axis toward (lx - ux, lz - uz)
        tilt = math.degrees(math.atan2(ux - lx, uz - lz))
        yield bump, lx, lz, tilt


def test_rear_shock_reference_lengths():
    want = {-p.REAR_TRAVEL_DROOP: p.SHOCK_LEN_DROOP, 0.0: p.SHOCK_LEN_STATIC, p.REAR_TRAVEL_BUMP: p.SHOCK_LEN_BUMP}
    for bump, lx, lz, _ in rear_shock_dummies():
        if bump in want:
            assert math.hypot(p.REAR_SHOCK_UPPER[0] - lx, p.REAR_SHOCK_UPPER[2] - lz) == pytest.approx(want[bump], abs=.2)


def test_rear_shock_sweep_clears_chassis(rear_ax):
    ux, uy, uz = p.REAR_SHOCK_UPPER
    m = p.GAP_MOVING - .02
    mouth = p.SHOCK_LEN_DROOP - p.SHOCK_TUBE_MOUTH
    ey_pin, ex_perp = p.SHOCK_ENVELOPE          # rotated 90 deg about Z: pin axis along Y!
    for bump, lx, lz, tilt in rear_shock_dummies():
        spring = box(-ex_perp / 2 - m, ex_perp / 2 + m, -ey_pin / 2 - m, ey_pin / 2 + m, -70, -mouth + m)
        tube = cyl_z(0, 0, p.SHOCK_TUBE_OD / 2 + m, -mouth, -9.0)
        eye = cyl_y(0, 0, p.SHOCK_EYE_D / 2, -p.SHOCK_EYE_W / 2, p.SHOCK_EYE_W / 2)
        for name, s in (("spring", spring), ("tube", tube), ("eye", eye)):
            s = s.rotate((0, 0, 0), (0, 1, 0), tilt).translate((ux, uy, uz))
            assert not clash(rear_ax, both(s)), (name, bump)


def test_rear_shock_screw_fits_and_engages(rear_ax):
    deck = rear_ax["rear_shock_deck"]
    ux, _, uz = p.REAR_SHOCK_UPPER
    seat = c.REAR_SHOCK_SEAT_Y
    for s in (1, -1):
        y0, y1 = sorted((s * seat, s * (seat - 20)))
        h0, h1 = sorted((s * seat, s * (seat + p.M3_HEAD_H)))
        screw = cyl_y(ux, uz, p.M3_PILOT / 2 - .01, y0, y1).union(cyl_y(ux, uz, p.M3_HEAD_D / 2, h0, h1))
        assert overlap(deck, screw) < .05
        k0, k1 = sorted((s * seat, s * 100))
        assert overlap(deck, cyl_y(ux, uz, 1.6, k0, k1)) < .05
        t0, t1 = sorted((s * c.REAR_SHOCK_Y0, s * (seat - 20)))
        thread = cyl_y(ux, uz, 1.5, t0, t1).cut(cyl_y(ux, uz, p.M3_PILOT / 2, t0, t1))
        assert overlap(deck, thread) == pytest.approx(thread.val().Volume(), rel=.02)
        assert c.REAR_SHOCK_Y0 - (seat - 20) >= p.M3_MIN_ENGAGE


def test_rear_pivot_clevis_and_screw(rear_ax):
    mod = rear_ax["rear_module"]
    px, pz = p.REAR_PIVOT_XZ
    seat = c.REAR_CLEVIS_SEAT_Y
    for s in (1, -1):
        # Trailing-arm eye (8.0 mm wide, R=6.0) fits cleanly inside 8.4 mm clevis gap
        g0, g1 = sorted((s * (p.REAR_ARM_Y - p.REAR_ARM_W / 2), s * (p.REAR_ARM_Y + p.REAR_ARM_W / 2)))
        assert overlap(mod, cyl_y(px, pz, 6.0, g0, g1)) < .05
        # M3x20 horizontal pivot bolt
        y0, y1 = sorted((s * seat, s * (seat - 20)))
        h0, h1 = sorted((s * seat, s * (seat + p.M3_HEAD_H)))
        screw = cyl_y(px, pz, p.M3_PILOT / 2 - .01, y0, y1).union(cyl_y(px, pz, p.M3_HEAD_D / 2, h0, h1))
        assert overlap(mod, screw) < .05
        k0, k1 = sorted((s * seat, s * 90))
        assert overlap(mod, cyl_y(px, pz, 1.6, k0, k1)) < .05
        t0, t1 = sorted((s * c.REAR_CLEVIS_Y0, s * (seat - 20)))
        thread = cyl_y(px, pz, 1.5, t0, t1).cut(cyl_y(px, pz, p.M3_PILOT / 2, t0, t1))
        assert overlap(mod, thread) == pytest.approx(thread.val().Volume(), rel=.02)
        assert c.REAR_CLEVIS_Y0 - (seat - 20) >= p.M3_MIN_ENGAGE


# --- vertical M3x12 screws (front & rear) ------------------------------------
FRONT_SCREWS = [("front_shock_deck", "front_module", sx * 25, sy * 15.5, c.DECK_Z1 - c.HEAD_SINK, -1)
                for sx in (1, -1) for sy in (1, -1)]
FRONT_SCREWS += [("front_skid_plate", "front_module", s * 25, 0, p.MODULE_BOTTOM_Z - p.SKID_T + c.HEAD_SINK, 1)
                 for s in (1, -1)]
FRONT_SCREWS += [("servo_lid", "front_shock_deck", c.LID_X, s * c.LID_SCREW_Y, c.LID_SEAT_Z, -1)
                 for s in (1, -1)]
FRONT_SCREWS += [("front_module", "tub", c.LOCK_X, 0, p.MODULE_BOTTOM_Z + c.HEAD_SINK, 1)]

REAR_SCREWS = [("rear_shock_deck", "rear_module", dx, sy * c.REAR_DECK_SCREW_Y, c.REAR_DECK_TOP_Z - c.HEAD_SINK, -1)
               for dx in c.REAR_DECK_SCREW_X for sy in (1, -1)]
REAR_SCREWS += [("rear_skid_plate", "rear_module", c.REAR_SKID_SCREW[0], sy * c.REAR_SKID_SCREW[1],
                 p.MODULE_BOTTOM_Z - p.SKID_T + c.HEAD_SINK, 1) for sy in (1, -1)]
REAR_SCREWS += [("rear_bumper_clip", "rear_module", c.REAR_CLIP_SCREW[0], sy * c.REAR_CLIP_SCREW[1],
                 p.MODULE_BOTTOM_Z - p.SKID_T + c.HEAD_SINK, 1) for sy in (1, -1)]
REAR_SCREWS += [("rear_module", "tub", c.REAR_LOCK_X, 0, p.MODULE_BOTTOM_Z + c.HEAD_SINK, 1)]


@pytest.mark.parametrize("head,thread,x,y,seat,d", FRONT_SCREWS)
def test_front_m3x12_reaches_and_engages(front_ax, head, thread, x, y, seat, d):
    parts = dict(front_ax, tub=c.tub().translate((-p.FRONT_AXLE_X, 0, 0)))
    if head == "front_shock_deck":
        del parts["servo_lid"]
    z0, z1 = sorted((seat, seat + d * 12))
    shank = cyl_z(x, y, p.M3_PILOT / 2 - .01, z0, z1)
    h0, h1 = sorted((seat, seat - d * 40))
    assert not clash(parts, shank.union(cyl_z(x, y, p.M3_HEAD_D / 2, h0, h1))), "no path for screw or key"
    ring = cyl_z(x, y, 1.5, z0, z1).cut(cyl_z(x, y, p.M3_PILOT / 2, z0, z1))
    engaged = overlap(parts[thread], ring) / (ring.val().Volume() / 12)
    assert engaged >= p.M3_MIN_ENGAGE
    assert overlap(parts[head], ring) < .05
    assert overlap(parts[head], cyl_z(x, y, p.M3_HEAD_D / 2, *sorted((seat, seat + d * .3)))) > 2


@pytest.mark.parametrize("head,thread,x,y,seat,d", REAR_SCREWS)
def test_rear_m3x12_reaches_and_engages(rear_ax, head, thread, x, y, seat, d):
    parts = dict(rear_ax, tub=c.tub().translate((-p.REAR_AXLE_X, 0, 0)))
    z0, z1 = sorted((seat, seat + d * 12))
    shank = cyl_z(x, y, p.M3_PILOT / 2 - .01, z0, z1)
    h0, h1 = sorted((seat, seat - d * 40))
    assert not clash(parts, shank.union(cyl_z(x, y, p.M3_HEAD_D / 2, h0, h1))), "no path for screw or key"
    ring = cyl_z(x, y, 1.5, z0, z1).cut(cyl_z(x, y, p.M3_PILOT / 2, z0, z1))
    engaged = overlap(parts[thread], ring) / (ring.val().Volume() / 12)
    assert engaged >= p.M3_MIN_ENGAGE
    assert overlap(parts[head], ring) < .05
    assert overlap(parts[head], cyl_z(x, y, p.M3_HEAD_D / 2, *sorted((seat, seat + d * .3)))) > 2


# --- front servo -------------------------------------------------------------
def servo_dummy():
    x0, x1 = p.SERVO_BODY_X
    _, w, h = p.SERVO_BODY
    m, e = (x0 + x1) / 2, p.SERVO_EAR_SPAN / 2
    s = box(x0, x1, -w / 2, w / 2, p.SERVO_CASE_Z, p.SERVO_CASE_Z + h)
    s = s.union(box(m - e, m + e, -w / 2, w / 2, p.SERVO_EAR_Z, p.SERVO_EAR_Z + p.SERVO_EAR_T))
    ax_, ay = p.SERVO_AXIS
    za, zb = p.HORN_ADAPTER_Z
    s = s.union(cyl_z(ax_, ay, p.HORN_HUB_D / 2, za, p.SERVO_CASE_Z))
    s = s.union(cyl_z(ax_ - p.HORN_R, ay, p.HORN_ARM_W / 2, za, zb))
    s = s.union(box(ax_ - p.HORN_R, ax_, -p.HORN_ARM_W / 2, p.HORN_ARM_W / 2, za, zb))
    return s.union(cyl_z(ax_ - p.HORN_R, ay, p.HORN_PEG_D / 2, 3.6, za))


def test_servo_is_seated_and_clamped(front_ax):
    s = servo_dummy()
    assert not clash(front_ax, s)
    assert clash(front_ax, s.translate((0, 0, -.2))).keys() == {"front_shock_deck"}
    assert "servo_lid" in clash(front_ax, s.translate((0, 0, .2)))


def test_servo_lifts_straight_out_with_deck_fitted(front_ax):
    s, rest = servo_dummy(), {k: v for k, v in front_ax.items() if k != "servo_lid"}
    for dz in range(0, 64, 4):
        assert not clash(rest, s.translate((0, 0, dz))), dz
        assert not clash(rest, front_ax["servo_lid"].translate((0, 0, dz))), dz


def test_horn_swings_clear(front_ax):
    x, y = p.SERVO_AXIS
    s = servo_dummy().intersect(box(-60, 60, -60, 60, 0, p.HORN_ADAPTER_Z[1]))
    for deg in (-44, -22, 22, 44):
        assert not clash(front_ax, s.rotate((x, y, 0), (x, y, 1), deg)), deg


# --- assembly, dovetails, bumpers and service --------------------------------
def test_tub_drops_onto_both_modules(car):
    mods = {n: car[n] for n in ("front_module", "rear_module")}
    for dz in (.05, 5, 15, 30, 45):
        assert not clash(mods, car["tub"].translate((0, 0, dz))), dz
    # Landing load: dovetail tops meet closed groove at BOTH ends. Pulling apart: dovetails hold BOTH ends.
    assert overlap(car["tub"].translate((0, 0, -.3)), mods["front_module"]) > 5
    assert overlap(car["tub"].translate((0, 0, -.3)), mods["rear_module"]) > 5
    assert overlap(mods["front_module"].translate((.6, 0, 0)), car["tub"]) > 1
    assert overlap(mods["rear_module"].translate((-.6, 0, 0)), car["tub"]) > 1


def test_battery_lifts_straight_out(car):
    keep = {n: s for n, s in car.items() if n not in ("battery", "battery_strap", "shell")}
    x, y, z = p.BATTERY
    m = p.BATTERY_CLEAR
    path = box(-x / 2 - m, x / 2 + m, -y / 2 - m, y / 2 + m, c.FLOOR_Z + 3, 120)
    base = box(-x / 2 - m, x / 2 + m, -y / 2 - m, y / 2 + m, c.FLOOR_Z + .01, c.FLOOR_Z + 3)
    assert not clash(keep, path)
    assert not clash(keep, base)


def test_battery_ends_have_room_for_wires(car):
    x0 = p.BATTERY[0] / 2 + p.BATTERY_CLEAR
    top = c.FLOOR_Z + p.BATTERY[2]
    rest = {n: s for n, s in car.items() if not n.startswith("battery")}
    for k in (1, -1):
        for y in p.BATTERY_CELL_Y:
            zone = box(*sorted((k * x0, k * (x0 + p.BATTERY_WIRE - .01))), y - 7.5, y + 7.5, c.FLOOR_Z + 3, top)
            assert not clash(rest, zone.intersect(c._plan(p.TUB_WALL, 70, -30, 60))), (k, y)
            tab = box(*sorted((k * x0, k * (x0 + 2))), y - 3.5, y + 3.5, c.FLOOR_Z + 3, 60)
            assert not clash({n: s for n, s in rest.items() if n != "shell"}, tab), (k, y)
    for k in (1, -1):
        assert overlap(car["battery"].translate((k * 1.5, 0, 0)), car["tub"]) > 1


def test_shell_comes_off(car):
    """Press the fingers, tilt about the front tongues, slide back, lift — clears front AND rear modules."""
    rest = {n: s for n, s in car.items() if n != "shell"}
    y = c.FINGER_Y1
    hook = box(-5, 5, y + .001, y + 5, c.HOOK_Z - 1, p.SHELL_BASE_Z - 1)
    s = car["shell"].cut(c._finger_frame(hook, 1)).cut(c._finger_frame(hook, -1))
    path = [(1, 0, 0), (2, 0, 0), (4, 0, 0), (6, 0, 0), (6, 0, .3), (9, -1.5, .4), (9, -3, .4)]
    path += [(9, -3, dz) for dz in (5, 15, 30, 60)]
    for deg, dx, dz in path:
        assert not clash(rest, s.rotate((79, 0, 15), (79, 1, 15), deg).translate((dx, 0, dz))), (deg, dx, dz)


def test_shell_is_latched(car):
    assert overlap(car["shell"].translate((0, 0, .8)), car["tub"]) > 1
    strain = 1.5 * c.FINGER_T * c.FINGER_HOOK / c.FINGER_L ** 2
    assert strain < .015


def test_sleds_lift_out(car):
    for n, over in (("signal_sled", ("esp32", "driver_1")),
                    ("power_sled", ("bms", "buck_3v", "buck_5v", "capacitor", "fuse"))):
        tub = {"tub": car["tub"], "battery": car["battery"]}
        lifted = car[n].translate((0, 0, 8))
        for dz in (0, 15, 30, 45):
            assert not clash(tub, lifted.translate((0, 0, dz))), (n, dz)
        assert all(k in car for k in over)


def test_front_bumper_slides_on_from_below(front_ax):
    for dz in (0, -5, -12, -24):
        assert overlap(front_ax["bumper"].translate((0, 0, dz)), front_ax["front_module"]) < .05
    assert overlap(front_ax["bumper"].translate((0, 0, -1)), front_ax["front_skid_plate"]) > 1
    assert overlap(front_ax["bumper"].translate((1, 0, 0)), front_ax["front_module"]) > 1


def test_rear_bumper_slides_on_from_below(rear_ax):
    for dz in (0, -5, -12, -24):
        assert overlap(rear_ax["bumper"].translate((0, 0, dz)), rear_ax["rear_module"]) < .05
    assert overlap(rear_ax["bumper"].translate((0, 0, -1)), rear_ax["rear_bumper_clip"]) > 1
    assert overlap(rear_ax["bumper"].translate((-1, 0, 0)), rear_ax["rear_module"]) > 1


def test_wire_ways_are_open(car):
    for k in (1, -1):
        assert not clash({n: car[n] for n in ("tub", "front_module", "rear_module")},
                         box(*sorted((k * 73, k * 88)), -5.5, 5.5, -4, 10))
    for s in (1, -1):
        assert overlap(car["front_module"], cyl_x(s * 19, 1, 3, 96, 104)) < .05
    # 8x6 mm rear motor-wire exit notch through power_sled rear lip
    nw, nh = c.MOTOR_WIRE_NOTCH
    notch_probe = box(-73.0, -70.1, -nw / 2 + .2, nw / 2 - .2, 3.2, 3.2 + nh - .4)
    assert overlap(car["power_sled"], notch_probe) < .05


def test_cooling_openings():
    tail = c.shell().intersect(box(-79.9, -79.8, -60, 60, p.SHELL_BASE_Z, 80)).val().Volume() / .1
    b = c._body(0, -80.0, 80.0, p.SHELL_BASE_Z).intersect(box(-79.9, -79.8, -60, 60, 0, 80)).val().Volume() / .1
    assert b - tail >= 400

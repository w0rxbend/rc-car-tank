"""The whole car: every real part, every screw and the envelopes of the bought parts, across travel and steering."""
import itertools
import math
from collections import Counter

import pytest

from rc_cad import car, chassis, front_corner as fc, params as p, rear_drive as rd, suspension as sus

TOUCH = 0.05            # mm3: contact, not interference
BUMP, DROOP, RDROOP, LOCK = p.TRAVEL_BUMP, -p.TRAVEL_DROOP, -p.REAR_TRAVEL_DROOP, p.RACK_TRAVEL

# (front bump, rack, rear bump). rack = -LOCK turns the inner front wheel 25 deg left.
POSES = {
    "rest": (0, 0, 0),
    "steer_left": (0, -LOCK, 0),
    "steer_right": (0, LOCK, 0),
    "bump": (BUMP, 0, BUMP),
    "bump_left": (BUMP, -LOCK, BUMP),
    "bump_right": (BUMP, LOCK, BUMP),
    "droop": (DROOP, 0, RDROOP),
    "droop_left": (DROOP, -LOCK, RDROOP),
    "droop_right": (DROOP, LOCK, RDROOP),
    "nose_down": (BUMP, -LOCK, RDROOP),
    "tail_down": (DROOP, LOCK, BUMP),
}


def bounds(shape):
    b = shape.val().BoundingBox()
    return b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax


def box_gap(a, b):
    return math.hypot(*(max(a[i] - b[i + 3], b[i] - a[i + 3], 0) for i in range(3)))


def clashes(items):
    boxes = [bounds(s) for _, _, s in items]
    out = {}
    for i, j in itertools.combinations(range(len(items)), 2):
        if box_gap(boxes[i], boxes[j]) > 0:
            continue
        v = sum(s.Volume() for s in items[i][2].intersect(items[j][2]).solids().vals())
        if v > TOUCH:
            out[items[i][0], items[j][0]] = round(v, 2)
    return out


@pytest.fixture(scope="module")
def rest():
    return car.build(detail=False)


# --- Interference -----------------------------------------------------------------

@pytest.mark.parametrize("pose", POSES)
def test_nothing_overlaps(pose):
    front, rack, rear = POSES[pose]
    assert clashes(car.build(front, rack, rear, detail=False)) == {}


@pytest.mark.parametrize("rack", [-p.RACK_OVERTRAVEL, p.RACK_OVERTRAVEL])
def test_the_steering_stop_is_the_only_contact_at_overtravel(rack):
    """The rack can go a little past the stop angle; then the outer upright meets its hub and nothing else."""
    outer = "left" if rack > 0 else "right"
    assert set(clashes(car.build(0, rack, 0, detail=False))) <= {
        (f"front/{outer}/front_upright", f"front/{outer}/c_hub"),
    }


def test_the_check_can_fail(rest):
    """Guard against a vacuous check: sink the front deck by 1 mm and it must report front_module."""
    moved = [(n, c, s.translate((0, 0, -1)) if n == "front/front_shock_deck" else s) for n, c, s in rest]
    assert ("front/front_module", "front/front_shock_deck") in clashes(moved)


# --- Moving gaps to the chassis and body ---------------------------------------------

MOVING = (
    "c_hub", "lower_arm", "upper_arm", "tie_rod", "shock_rod", "shock_spring", "shock_tube", "front_upright",
    "rear_gearbox_body", "rear_gearbox_cover", "n20_motor",
    "rear_trailing_arm_left", "rear_trailing_arm_right", "rear_axle_clip",
)
PIVOTS = {
    ("lower_arm", "front_module"), ("lower_arm", "front_skid_plate"),
    ("upper_arm", "front_module"), ("upper_arm", "front_shock_deck"),
    ("shock_tube", "front_shock_deck"),
    ("shock_tube", "rear_shock_deck"),
    ("rear_trailing_arm_left", "rear_module"), ("rear_trailing_arm_right", "rear_module"),
}
WHEEL_GAP, PART_GAP = 3.0, p.GAP_MOVING
# End face of the lower journal behind the bumper. The arm can only slide 0.3 mm along its axis before it meets the ribs.
SPECIAL_GAP = {("lower_arm", "bumper"): p.JOURNAL_CLEAR + .25}


def kind(name):
    """Part name without its place; left and right front arms count as one."""
    return car.base(name).removesuffix("_mirrored")


def body_gaps(front, rack, rear):
    """(moving part, body part) -> smallest gap below 8 mm. Front & rear wheels count at every spin angle."""
    fixed = [(n, chassis.PRINTED[n]()) for n in ("tub", "shell")]
    for e in ("front", "rear"):
        for n in chassis.axle_parts(e):
            s = chassis.PRINTED[n]()
            if e == "rear" and n == "bumper":
                s = s.rotate((0, 0, 0), (0, 0, 1), 180)
            fixed.append((f"{e}/{n}", chassis.to_axle(s, e)))
    moving = [(n, s) for n, _, s in car.build(front, rack, rear, detail=False) if kind(n) in MOVING]
    f_sweep = fc.wheel_sweep()
    r_sweep = car.rear_wheel_sweep()
    for side in (1, -1):
        fw = sus.place_corner(f_sweep, sus.solve_pose(front, side * rack), side)
        moving.append((f"front/{side}/wheel", chassis.to_axle(fw, "front")))
        rw = rd.place_rear_wheel(r_sweep, side, rear)
        moving.append((f"rear/{side}/wheel", chassis.to_axle(rw, "rear")))
    fb = [bounds(s) for _, s in fixed]
    out = {}
    for n, s in moving:
        b = bounds(s)
        for (m, t), bt in zip(fixed, fb):
            if (kind(n), car.base(m)) not in PIVOTS and box_gap(b, bt) < 8:
                out[n, m] = s.val().distance(t.val())
    return out


@pytest.mark.parametrize("pose", POSES)
def test_moving_parts_keep_clear_of_the_body(pose):
    def need(a, b):
        return WHEEL_GAP if a.endswith("wheel") else SPECIAL_GAP.get((kind(a), car.base(b)), PART_GAP)
    bad = {k: round(d, 2) for k, d in body_gaps(*POSES[pose]).items() if d < need(*k)}
    assert not bad


def test_ground_clearance(rest):
    low = min(bounds(chassis.PRINTED[n]())[2] for n in chassis.PRINTED if n not in ("shell", "battery_strap"))
    assert low - p.GROUND_Z == pytest.approx(p.TIRE_OD / 2 - 22.4, abs=.1)
    assert low - p.GROUND_Z - BUMP > 3           # still well off the ground when the springs go solid
    # Live rear gearbox pod & trailing arms also stay well clear of the ground at rest and full bump.
    pod_zmin = min(bounds(s)[2] for n, _, s in rest if car.base(n) in ("rear_gearbox_body", "rear_gearbox_cover"))
    assert pod_zmin - p.GROUND_Z >= 36.5
    bump_items = car.build(BUMP, 0.0, BUMP, detail=False)
    pod_bump_zmin = min(bounds(s)[2] for n, _, s in bump_items
                        if car.base(n) in ("rear_gearbox_body", "rear_gearbox_cover"))
    assert pod_bump_zmin - p.GROUND_Z - BUMP >= 30.0


# --- Completeness -----------------------------------------------------------------------

def test_quantities_match_the_assembly(rest):
    seen = Counter(car.base(n) for n, _, _ in rest)
    assert {n: seen[n] for n in car.PRINTED if n not in car.FIXTURES} == {
        n: q for n, q in car.QTY.items() if n not in car.FIXTURES
    }


def test_screw_counts(rest):
    """100% M3 button-head fasteners (ZERO M2): 38x M3x12, 16x M3x20, 5x M3x30 = 59 total."""
    screw_names = [car.base(n) for n, _, _ in rest if "screw" in n]
    assert all("M2" not in n for n in screw_names)
    count = Counter(n.split("_")[1] for n in screw_names)
    assert count == {"M3x12": 38, "M3x20": 16, "M3x30": 5}
    assert sum(count.values()) == 59


def test_mass_budget():
    """Volume-based mass estimate stays under 1400 g with 100x44 crawler tires."""
    printed = sum(row[3] for row in car.mass_table())
    total = printed + car.screw_mass() + sum(car.BOUGHT_G.values())
    assert total < 1400


def test_gearbox_cover_toggle_and_explode():
    closed = {n for n, _, _ in car.build(detail=False, gearbox_cover=True)}
    opened = {n for n, _, _ in car.build(detail=False, gearbox_cover=False)}
    assert "rear/rear_gearbox_cover" in closed and "rear/rear_gearbox_cover" not in opened
    assert "rear/gear_stage1_drive" in opened and "rear/compound_laygear" in opened and "rear/gear_stage2_output" in opened
    # Explode returns finite 3-tuples for non-hidden parts and None only for loose/exploded screws.
    for n in closed:
        off = car.explode(n)
        if off is not None:
            assert len(off) == 3


def test_the_detailed_view_stays_inside_the_checked_envelopes(rest):
    env = {n: bounds(s) for n, _, s in rest}
    for n, _, s in car.build():
        k = {"cells": "battery", "battery_holder": "battery"}.get(n, "esp32" if n.startswith("esp32") else None)
        if k:
            b, e = bounds(s), env[k]
            assert all(b[i] >= e[i] - .01 and b[i + 3] <= e[i + 3] + .01 for i in range(3)), n


def test_overall_size(rest):
    b = [bounds(s) for _, _, s in rest]
    size = [max(x[i + 3] for x in b) - min(x[i] for x in b) for i in range(3)]
    assert p.BUMPER_X[1] >= p.TIRE_OD / 2 + 4      # the bumper, not the wheels, meets a flat wall first
    want = [
        p.WHEELBASE + 2 * max(p.TIRE_OD / 2, p.BUMPER_X[1]),
        p.TRACK + 2 * p.TIRE_Y[1],
        p.TIRE_OD / 2 + max(s[3] for s in p.BODY_STATIONS),
    ]
    assert size == pytest.approx(want, abs=1.5)


@pytest.mark.parametrize("name", car.PRINTED)
def test_every_part_fits_the_printer_with_its_brim(name):
    b = car.PRINT_POSE[name](car.PRINTED[name]()).val().BoundingBox()
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT and b.zlen <= p.MAX_PRINT and abs(b.zmin) < 1e-3

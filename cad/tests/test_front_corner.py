"""Front free-wheeling 6804 corner: valid solids, fits, bearing isolation, spin, steering, tire and printability."""
import itertools
import math
import os
import subprocess
import sys

import numpy as np
import pytest
from rc_cad import front_corner as fc, params as p

ASSEMBLED = fc.STEERED + ("bench_fork",)


@pytest.fixture(scope="module")
def parts():
    return fc.parts()


def overlap(a, b):
    return sum(s.Volume() for s in a.intersect(b).solids().vals())


@pytest.mark.parametrize("name", fc.PRINTED)
def test_printed_part_is_one_valid_solid(parts, name):
    assert parts[name].solids().size() == 1
    assert parts[name].val().isValid()


def test_bought_bearing_is_one_valid_solid(parts):
    assert parts["bearing_6804"].solids().size() == 1
    assert parts["bearing_6804"].val().isValid()


@pytest.mark.parametrize("name", fc.PRINTED)
def test_print_pose_fits_the_bed(parts, name):
    b = fc.PRINT_POSE[name](parts[name]).val().BoundingBox()
    assert b.zmin == pytest.approx(0, abs=1e-3)
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT
    assert b.zlen <= p.MAX_PRINT


def test_print_data_is_complete_and_quantities_match():
    for table in (fc.PRINT_POSE, fc.MATERIAL, fc.QTY):
        assert set(table) == set(fc.PRINTED)
    for n in ("front_upright", "spindle_cap", "front_rim", "front_hub_cap"):
        assert fc.QTY[n] == 2
    for n in ("tire", "rim_ring"):
        assert fc.QTY[n] == 4
    for n in ("bench_fork", "coupon_bearing"):
        assert fc.QTY[n] == 1


def test_no_interference_at_rest(parts):
    bad = {}
    for a, b in itertools.combinations(ASSEMBLED, 2):
        v = overlap(parts[a], parts[b])
        if v > 0.05:
            bad[a, b] = round(v, 2)
    assert not bad


@pytest.mark.parametrize("deg", [-p.MAX_STEER, -12, 12, p.MAX_STEER])
def test_steering_clears_fork(parts, deg):
    bad = {n: v for n in fc.STEERED
           if (v := overlap(fc.steer(parts[n], deg), parts["bench_fork"])) > 0.05}
    assert not bad


def test_wheel_spins_clear_of_upright_and_spindle_cap(parts):
    for deg in (0, 15, 30, 45, 60, 75):
        for n in ("front_rim", "front_hub_cap"):
            turned = fc.turn(parts[n], deg)
            for static in ("front_upright", "spindle_cap", "bearing_6804"):
                assert overlap(turned, parts[static]) < 0.05, (n, static, deg)


def test_wheel_sweep_contains_the_wheel(parts):
    sweep = fc.wheel_sweep()
    for n in fc.ROTATING:
        outside = parts[n].cut(sweep)
        # Closed center cap disc (r <= FRONT_LIP_ID/2) sits inside the housing out of reach of external parts.
        assert all(s.Volume() < .05 or s.BoundingBox().zmax <= p.FRONT_LIP_ID / 2 + 1.5
                   for s in outside.solids().vals()), n


def test_bearing_6804_race_isolation(parts):
    """6804 inner race touches ONLY upright/spindle_cap; outer race touches ONLY rim/hub_cap (radial gap >= 0.4 mm)."""
    y0, y1 = p.FRONT_BRG_Y0, p.FRONT_BRG_Y1
    inner_race = fc.cyl(fc.BRG_INNER_RACE_OD, y0, y1).cut(fc.cyl(p.FRONT_BRG_ID, y0 - 1, y1 + 1))
    outer_race = fc.cyl(p.FRONT_BRG_OD, y0, y1).cut(fc.cyl(fc.BRG_OUTER_RACE_ID, y0 - 1, y1 + 1))

    # Inner race: zero overlap with all parts, radial gap >= 0.4 mm to rotating parts, axial clamp by stationary parts.
    for n in ("front_rim", "front_hub_cap"):
        assert parts[n].val().distance(inner_race.val()) >= 0.4, (n, "too close to inner race")
    assert overlap(inner_race.translate((0, -0.2, 0)), parts["front_upright"]) > 5.0
    assert overlap(inner_race.translate((0, 0.2, 0)), parts["spindle_cap"]) > 5.0
    # Verify inner-race abutment stays inside the inner race OD (never touches shield).
    assert p.FRONT_SHOULDER_D <= fc.BRG_INNER_RACE_OD - 0.2

    # Outer race: radial gap >= 0.4 mm to stationary parts, axial capture by rotating parts.
    for n in ("front_upright", "spindle_cap"):
        assert parts[n].val().distance(outer_race.val()) >= 0.4, (n, "too close to outer race")
    assert overlap(outer_race.translate((0, -0.2, 0)), parts["front_rim"]) > 5.0
    assert overlap(outer_race.translate((0, 0.2, 0)), parts["front_hub_cap"]) > 5.0
    # Verify outer-race lip stays outside the outer race ID (never touches shield).
    assert p.FRONT_LIP_ID >= fc.BRG_OUTER_RACE_ID + 0.2


def test_upright_is_z_symmetric_and_solid(parts):
    u = parts["front_upright"]
    flipped = u.mirror("XY")
    assert overlap(u, flipped) == pytest.approx(u.val().Volume(), rel=1e-3)


def test_spindle_cap_screw_engages_and_clears_hub_cap(parts):
    """1x M3x12 center screw clamps spindle_cap; head stays >= 1.0 mm clear of rotating front_hub_cap."""
    seat = p.FRONT_BRG_Y1 + p.FRONT_SPINDLE_CAP_T
    tip = seat - 12.0
    assert (p.FRONT_BRG_Y1 - 0.15) - tip >= p.M3_MIN_ENGAGE
    shaft = fc.cyl(p.M3_PILOT - 0.1, tip, seat)
    head = fc.cyl(p.M3_HEAD_D, seat, seat + p.M3_HEAD_H)
    screw = shaft.union(head)
    for n in ("front_upright", "spindle_cap", "bearing_6804", "front_rim", "front_hub_cap"):
        assert overlap(screw, parts[n]) < 0.01, n
    assert parts["front_hub_cap"].val().distance(head.val()) >= 1.0
    assert parts["front_hub_cap"].val().distance(parts["spindle_cap"].val()) >= 1.0


def test_hub_cap_screws_engage_and_stay_inside_housing(parts):
    """3x M3x12 screws engage >= 5 mm into front_rim and stay inside the housing."""
    seat = p.FRONT_HOUSING_Y1 + p.FRONT_PLATE_T
    tip = seat - 12.0
    housing_y0 = p.FRONT_BRG_Y0 - p.FRONT_LIP_T
    assert p.FRONT_HOUSING_Y1 - max(tip, housing_y0) >= p.M3_MIN_ENGAGE
    assert tip > housing_y0
    # Radial wall checks: 2.225 mm to bearing bore, 1.55 mm to housing OD.
    assert p.FRONT_PLATE_SCREW_R - p.M3_PILOT / 2 - (p.FRONT_BRG_OD + p.SEAT_CLEAR) / 2 >= 2.2
    assert p.FRONT_HOUSING_OD / 2 - (p.FRONT_PLATE_SCREW_R + p.M3_PILOT / 2) >= 1.5
    screw = fc.cyl(p.M3_PILOT - 0.1, tip, seat, x=p.FRONT_PLATE_SCREW_R).union(
        fc.cyl(p.M3_HEAD_D, seat, seat + p.M3_HEAD_H, x=p.FRONT_PLATE_SCREW_R))
    for a in fc.SCREW_DEG:
        for n in ("front_rim", "front_hub_cap", "rim_ring", "bearing_6804"):
            assert overlap(fc.turn(screw, a), parts[n]) < 0.01, (a, n)


def test_coupon_bearing_has_all_features(parts):
    """Coupon has 32.00/32.05/32.15 bore rings, 20.00/19.95/19.85 stepped spindle post, and M3 pilot hole."""
    c = parts["coupon_bearing"]
    for i, bore in enumerate((32.00, 32.05, 32.15)):
        cx = i * 38.0
        # Inside bore is empty, ring wall just outside bore is solid.
        assert overlap(c, fc.vcyl(bore - 0.1, cx, 0, 1, 6)) < 0.01
        assert overlap(c, fc.vcyl(bore + 1.0, cx, 0, 1, 6)) > 5.0
    px, py = 38.0, -38.0
    # Stepped spindle post clears a 32 mm OD bearing slid down to z = 2.0.
    brg_ring = fc.vcyl(32.0, px, py, 2.1, 9.0).cut(fc.vcyl(20.1, px, py, 1.5, 9.5))
    assert overlap(c, brg_ring) < 0.01
    # Central M3 pilot hole is open.
    assert overlap(c, fc.vcyl(p.M3_PILOT - 0.1, px, py, 6.0, 17.0)) < 0.01


# --- Shared tire and accent ring ----------------------------------------------

def depth(shape, y, deg):
    """Material met by a ray from the rim outwards."""
    ray = fc.turn(fc.vcyl(.1, 0, y, p.RIM_OD / 2 + .01, p.TIRE_OD / 2 + 2), deg)
    return overlap(ray, shape) / (math.pi * .05 ** 2)


def test_ring_snaps_on_and_locks_the_tire(parts):
    ring, tire, rim = (parts[n] for n in ("rim_ring", "tire", "front_rim"))
    assert overlap(ring.translate((0, .8, 0)), tire) > 1            # barbs hold in the bead
    for part in (tire, rim):                                        # the legs are keys between both
        assert overlap(fc.turn(ring, 2), part) > 1
    assert overlap(tire.translate((0, 1, 0)), ring) > 1             # and the ring holds the bead on the rim


def test_tire_has_its_size_and_deep_lugs(parts):
    v, _ = parts["tire"].val().tessellate(.05, .2)
    assert 2 * max(math.hypot(q.x, q.z) for q in v) == pytest.approx(p.TIRE_OD, abs=.3)
    assert (min(q.y for q in v), max(q.y for q in v)) == pytest.approx(p.TIRE_Y, abs=.05)
    carcass = parts["tire"].cut(fc.cyl(2 * p.TIRE_OD, -99, 99).cut(fc.cyl(2 * fc._tr(44.02), -99, 99)))
    assert fc._tr(50) - fc._tr(44) >= .4 * (p.TIRE_OD - p.RIM_OD) / 2            # 6 mm at 100 mm
    assert carcass.val().Volume() < parts["tire"].val().Volume() * .75


def test_tire_carcass_is_closed_and_keeps_its_wall(parts):
    """Between the lugs nothing is thinner than TIRE_WALL, and only the key hole goes through."""
    mid = sum(p.TIRE_Y) / 2
    angles = [i * fc.PITCH / 6 for i in range(6 * p.TIRE_LUGS)]
    for y in (mid - 11, mid - 5, mid, mid + 5):
        for a in angles:
            if min(a, 360 - a) < 4 and y < mid - 5:
                continue        # the key hole
            assert depth(parts["tire"], y, a) >= p.TIRE_WALL - .03, (y, a)


def test_scrub_radius():
    assert p.SCRUB == pytest.approx(sum(p.TIRE_Y) / 2 - p.PIVOT_Y)
    assert p.SCRUB <= 11.01


@pytest.mark.parametrize("name, allowed", [("tire", 90), ("rim_ring", 1)])
def test_prints_without_support(parts, name, allowed):
    """Area of faces flatter than 45 deg that look down at the bed. The tire has 0.9 mm tongues, 14 short ledges."""
    v, t = fc.PRINT_POSE[name](parts[name]).val().tessellate(.02, .1)
    v = np.array([q.toTuple() for q in v])
    a, b, c = (v[[k[i] for k in t]] for i in range(3))
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1)
    ok = area > 1e-9
    down, z = n[ok, 2] / area[ok], ((a + b + c) / 3)[ok, 2]
    assert (area[ok] / 2)[(down < -.75) & (z > .05)].sum() < allowed
    assert (area[ok] / 2)[(down < -.99) & (z < .02)].sum() > 350      # flat first layer


def test_hub_cap_and_spindle_cap_print_without_support(parts):
    """Above the shallow 2 mm M3 counterbore seats, front_hub_cap and spindle_cap have zero overhangs."""
    for name, z_cut in (("front_hub_cap", 2.2), ("spindle_cap", 0.05)):
        v, t = fc.PRINT_POSE[name](parts[name]).val().tessellate(.02, .1)
        v = np.array([q.toTuple() for q in v])
        a, b, c = (v[[k[i] for k in t]] for i in range(3))
        n = np.cross(b - a, c - a)
        area = np.linalg.norm(n, axis=1)
        ok = area > 1e-9
        down, z = n[ok, 2] / area[ok], ((a + b + c) / 3)[ok, 2]
        assert (area[ok] / 2)[(down < -.75) & (z > z_cut)].sum() < 1.0, name
        assert (area[ok] / 2)[(down < -.99) & (z < .02)].sum() > 250, name


@pytest.mark.skipif("RC_TIRE" in os.environ, reason="already running with another tire")
def test_the_smaller_fallback_tire_passes_too():
    """RC_TIRE=88x40 fallback: the same front corner tests in a fresh process."""
    r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-x", __file__],
                       env=os.environ | {"RC_TIRE": "88x40"},
                       cwd=os.path.dirname(os.path.dirname(__file__)), capture_output=True, text=True)
    assert r.returncode == 0, r.stdout[-2000:]


def test_rim_wall(parts):
    for y in (-14, -10, -5.5, -3, 0, 3, 5.5, 9):
        ray = fc.turn(fc.vcyl(.1, 0, y, 30, 45), 15)
        assert overlap(ray, parts["front_rim"]) / (3.1416 * .05 ** 2) >= p.RIM_WALL - .02, y


def test_kingpin_key_hole_lines_up_through_rim_and_tire(parts):
    key = fc.vcyl(2.5, 0, p.PIVOT_Y, p.HUB_FORK_Z[1] + p.M3_HEAD_H, 60)
    assert overlap(key, parts["front_rim"]) == overlap(key, parts["tire"]) == 0

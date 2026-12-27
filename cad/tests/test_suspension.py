"""Front suspension & steering + rear trailing-arm shock kinematics, checked on real solids."""
import itertools
import math

import pytest
from rc_cad import front_corner as fc, params as p, springs, suspension as sus
from rc_cad.front_corner import block, vcyl
from rc_cad.suspension import xcyl

TOUCH = 0.05            # mm3: contact, not interference
MOVING = p.GAP_MOVING   # mm between parts that are not joined
WHEEL = 2.5             # mm to rim and tire
# Joined or guided pairs: they may touch, but not overlap.
JOINTS = {frozenset(x.split()) for x in (
    "front_upright c_hub", "front_upright tie_rod", "c_hub lower_arm", "c_hub upper_arm",
    "lower_arm shock_rod", "shock_rod shock_tube", "shock_rod shock_spring",
    "shock_tube shock_spring", "tie_rod rack", "rack peg_carrier", "rack saver_spring",
    "peg_carrier saver_spring", "peg_carrier horn_adapter", "rack horn_adapter",
    "saver_spring horn_adapter", "horn_adapter servo")}
INSIDE_WHEEL = {n for n in fc.STEERED if n != "front_upright"}


def overlap(a, b):
    return sum(s.Volume() for s in a.intersect(b).solids().vals())


def box_gap(a, b):
    a, b = a.val().BoundingBox(), b.val().BoundingBox()
    d = [max(getattr(a, k + "min") - getattr(b, k + "max"), getattr(b, k + "min") - getattr(a, k + "max"), 0)
         for k in "xyz"]
    return math.hypot(*d)


@pytest.fixture(scope="module")
def printed():
    return {n: f() for n, f in sus.PRINTED.items()}


def left(bump=0.0, rack=0.0):
    """Front left side and centre parts; the wheel is replaced by its swept volume."""
    out = {n.split("/")[-1]: s for n, _, s in sus.front_axle(bump, rack)
           if not n.startswith("right/") and n.split("/")[-1] not in INSIDE_WHEEL}
    out["wheel"] = sus.place_corner(fc.wheel_sweep(), sus.solve_pose(bump, rack))
    return out


# --- Parts --------------------------------------------------------------------

@pytest.mark.parametrize("name", sus.PRINTED)
def test_printed_part_is_one_valid_solid(printed, name):
    assert printed[name].solids().size() == 1
    assert printed[name].val().isValid()


@pytest.mark.parametrize("name", sus.PRINTED)
def test_print_pose_fits_the_bed(printed, name):
    b = sus.PRINT_POSE[name](printed[name]).val().BoundingBox()
    assert b.zmin == pytest.approx(0, abs=1e-3)
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT
    assert b.zlen <= p.MAX_PRINT


def test_print_data_is_complete_and_quantities_match():
    for table in (sus.PRINT_POSE, sus.MATERIAL, sus.QTY):
        assert set(table) == set(sus.PRINTED)
    assert "toe_bar" not in sus.PRINTED and "toe_lock" not in sus.PRINTED
    assert sus.QTY["c_hub"] == 2
    assert sus.QTY["tie_rod"] == 2
    for n in ("lower_arm", "lower_arm_mirrored", "upper_arm", "upper_arm_mirrored",
              "rack", "peg_carrier", "saver_spring", "horn_adapter"):
        assert sus.QTY[n] == 1
    for n in ("shock_rod", "shock_tube", "shock_spring"):
        assert sus.QTY[n] == 4


def test_hub_fits_both_sides(printed):
    h = printed["c_hub"]
    assert overlap(h, h.mirror("XY")) == pytest.approx(h.val().Volume(), rel=1e-3)


# --- Front kinematics ---------------------------------------------------------

@pytest.mark.parametrize("bump, toe, camber, length, lower, upper", [
    (-7, -0.29, 1.0, 76.0, -7.2, -8.3), (0, 0, 0, 71.5, 0, 0),
    (5, 0.00, -0.8, 68.3, 5.1, 5.9), (14, -0.37, -2.6, 62.5, 14.1, 16.6)])
def test_pose_matches_the_spec(bump, toe, camber, length, lower, upper):
    q = sus.solve_pose(bump)
    assert q["z"] == pytest.approx(bump, abs=1e-6)
    assert q["toe"] == pytest.approx(toe, abs=0.02)
    for key, want in (("camber", camber), ("shock_len", length), ("lower_deg", lower), ("upper_deg", upper)):
        assert q[key] == pytest.approx(want, abs=0.06), key


@pytest.mark.parametrize("rack, deg", [(-7.8, 25.1), (7.8, -20.6), (-8.4, 27.7), (8.4, -22.2)])
def test_steering_angles(rack, deg):
    assert sus.solve_pose(0, rack)["toe"] == pytest.approx(deg, abs=0.06)


# --- Rear live-axle trailing-arm kinematics & shared shock reuse --------------

@pytest.mark.parametrize("bump, want_len", [
    (-p.REAR_TRAVEL_DROOP, p.SHOCK_LEN_DROOP),
    (0.0, p.SHOCK_LEN_STATIC),
    (p.REAR_TRAVEL_BUMP, p.SHOCK_LEN_BUMP),
])
def test_rear_pose_matches_shock_spec(bump, want_len):
    q = sus.solve_rear_pose(bump)
    assert q["z"] == pytest.approx(bump, abs=1e-6)
    assert q["shock_len"] == pytest.approx(want_len, abs=0.07)
    # Axle stays at exact REAR_ARM_LEN from trailing-arm hinge.
    assert math.dist((q["x"], q["z"]), p.REAR_PIVOT_XZ) == pytest.approx(p.REAR_ARM_LEN, abs=1e-6)
    # Lower shock eye stays in the Y = REAR_ARM_Y plane (planar XZ motion -> zero binding).
    assert q["shock_eye"][1] == pytest.approx(p.REAR_ARM_Y, abs=1e-9)


def test_rear_shocks_assemble_cleanly_and_eyes_align_to_y():
    """Exact same front shock STLs work on the rear with eyes coaxial to Y and zero interference."""
    for bump in (-p.REAR_TRAVEL_DROOP, 0.0, p.REAR_TRAVEL_BUMP):
        pose = sus.solve_rear_pose(bump)
        shocks = sus.rear_shocks(bump)
        assert len(shocks) == 6
        bad = {}
        for (a, _, sa), (b, _, sb) in itertools.combinations(shocks, 2):
            if box_gap(sa, sb) == 0 and (v := overlap(sa, sb)) > TOUCH:
                bad[a, b] = round(v, 2)
        assert not bad, (bump, bad)

        # Verify upper and lower M3 eye pins (parallel to Y) pass cleanly through both eyes.
        ex, ey, ez = pose["shock_eye"]
        ux, uy, uz = p.REAR_SHOCK_UPPER
        by_name = {n: s for n, _, s in shocks}
        for side, tag in ((1, "left"), (-1, "right")):
            low_pin = fc.cyl(p.M3_PIVOT - 0.1, side * ey - 4, side * ey + 4, x=ex, z=ez)
            up_pin = fc.cyl(p.M3_PIVOT - 0.1, side * uy - 4, side * uy + 4, x=ux, z=uz)
            assert overlap(low_pin, by_name[f"{tag}/shock_rod"]) < 0.01
            assert overlap(up_pin, by_name[f"{tag}/shock_tube"]) < 0.01
            # Verify the eye solid actually surrounds each pin.
            low_ring = fc.cyl(p.SHOCK_EYE_D - 1.0, side * ey - 2, side * ey + 2, x=ex, z=ez)
            up_ring = fc.cyl(p.SHOCK_EYE_D - 1.0, side * uy - 2, side * uy + 2, x=ux, z=uz)
            assert overlap(low_ring, by_name[f"{tag}/shock_rod"]) > 50
            assert overlap(up_ring, by_name[f"{tag}/shock_tube"]) > 50


def test_rear_shocks_clear_rear_bridge_spars_and_axle_tube():
    """Rear shocks stay >= GAP_MOVING clear of overhead spars and rear axle tube across full travel."""
    spars = []
    for s in (1, -1):
        ys = tuple(sorted((s * p.REAR_BRIDGE_Y[0], s * p.REAR_BRIDGE_Y[1])))
        spars.append(block((p.REAR_PROW_X[1], p.REAR_TUB_FACE_X), ys, p.REAR_BRIDGE_Z))
    axle_tube_static = fc.cyl(p.REAR_AXLE_TUBE_OD, -p.REAR_BUSH_Y[1], p.REAR_BUSH_Y[1])
    for bump in (-p.REAR_TRAVEL_DROOP, 0.0, p.REAR_TRAVEL_BUMP):
        pose = sus.solve_rear_pose(bump)
        axle_tube = sus.place_rear_pod(axle_tube_static, pose)
        for name, _, shape in sus.rear_shocks(bump):
            for spar in spars:
                assert shape.val().distance(spar.val()) >= MOVING, (bump, name, "spar")
            assert shape.val().distance(axle_tube.val()) >= MOVING, (bump, name, "axle_tube")


# --- Front clearance across travel and steering -------------------------------

@pytest.mark.parametrize("bump", [-7, 0, 14])
@pytest.mark.parametrize("rack", [-p.RACK_OVERTRAVEL, -7.8, 0, 7.8, p.RACK_OVERTRAVEL])
def test_clearance_across_travel_and_steering(bump, rack):
    bad = {}
    parts = left(bump, rack)
    for a, b in itertools.combinations(parts, 2):
        if abs(rack) > p.RACK_TRAVEL and {a, b} == {"front_upright", "c_hub"}:
            continue            # the steering stop itself, see test_hub_stop_acts_first
        need = WHEEL if "wheel" in (a, b) else MOVING
        if {a, b} == {"wheel", "front_upright"}:
            need = 1.0          # not a swinging pair: the housing runs concentric around the upright
        if box_gap(parts[a], parts[b]) >= need:
            continue
        if frozenset((a, b)) in JOINTS:
            v = overlap(parts[a], parts[b])
            if v > TOUCH:
                bad[a, b] = f"overlap {v:.2f} mm3"
        elif (d := parts[a].val().distance(parts[b].val())) < need:
            bad[a, b] = f"gap {d:.2f} mm"
    assert not bad


def screw_heads(pose):
    """Heads and protruding tips on the front left side: name -> (solid, parts it is allowed to touch)."""
    d, h = p.M3_HEAD_D, p.M3_HEAD_H
    out = {}
    for s in (1, -1):
        z = sorted((s * p.HUB_FORK_Z[1], s * (p.HUB_FORK_Z[1] + h)))
        out[f"kingpin{s}"] = sus.place_hub(vcyl(d, 0, p.PIVOT_Y, *z), pose), {"c_hub"}
    for n, inner, outer in (("lower", p.LOWER_INNER, p.LOWER_OUTER), ("upper", p.UPPER_INNER, p.UPPER_OUTER)):
        head = xcyl(d, -p.EAR_X[1] - h, -p.EAR_X[1], *outer)
        out[f"{n}_pin"] = sus.rot_x(head, pose[n + "_deg"], *inner), {n + "_arm"}
    side = -p.SHOCK_LUG_GAP / 2 - sus.LUG_NEAR_T
    out["shock"] = (sus.rot_x(xcyl(d, side - h, side, *p.SHOCK_LOWER), pose["lower_deg"], *p.LOWER_INNER),
                    {"lower_arm"})
    top = p.TIE_EYE_T / 2
    ax, ay = p.STEER_ARM
    z = p.TIE_OUTER[2] + top
    outer = vcyl(d, ax, ay, z, z + h).union(vcyl(3, ax, ay, z - 12, -2.5))
    out["tie_outer"] = sus.place_corner(outer, pose), {"tie_rod", "front_upright"}
    x, y, z = pose["tie_inner"]
    inner = vcyl(d, x, y, z + top, z + top + h)       # its tip ends inside the rack
    out["tie_inner"] = inner, {"tie_rod", "rack"}
    return out


@pytest.mark.parametrize("bump", [-7, 0, 14])
@pytest.mark.parametrize("rack", [-7.8, 7.8])
def test_screw_heads_have_room(bump, rack):
    parts, bad = left(bump, rack), {}
    for n, (screw, mates) in screw_heads(sus.solve_pose(bump, rack)).items():
        for m, s in parts.items():
            need = 0.0 if m in mates else MOVING
            if box_gap(screw, s) > need:
                continue
            if m in mates:
                if (v := overlap(screw, s)) > TOUCH:
                    bad[n, m] = f"overlap {v:.2f} mm3"
            elif (d := screw.val().distance(s.val())) < need:
                bad[n, m] = f"gap {d:.2f} mm"
    assert not bad


def test_both_front_sides_together():
    parts = [(n, s) for n, _, s in sus.front_axle(0.0, 3.0)]
    bad = {}
    for (a, sa), (b, sb) in itertools.combinations(parts, 2):
        if box_gap(sa, sb) == 0 and (v := overlap(sa, sb)) > TOUCH:
            bad[a, b] = round(v, 2)
    assert not bad


@pytest.mark.parametrize("side", [1, -1])
def test_hub_stop_acts_first(side):
    """The outer upright meets its hub at 22 deg while everything else still has room."""
    hub, up = sus._part(sus.c_hub), sus._part(fc.front_upright)
    for deg, hit in ((-p.HUB_STOP_DEG + 0.3, False), (-p.HUB_STOP_DEG - 0.5, True), (27.7, False)):
        q = sus.solve_pose(0) | {"toe": deg}
        v = overlap(sus.place_hub(hub, q, side), sus.place_corner(up, q, side))
        assert (v > 0.02) == hit, (deg, v)
    # The rack reaches the stop angle inside its own overtravel.
    assert abs(sus.solve_pose(0, p.RACK_OVERTRAVEL)["toe"]) > p.HUB_STOP_DEG
    for rack in (-p.RACK_OVERTRAVEL, p.RACK_OVERTRAVEL):
        for bump in (-7, 14):
            parts = left(bump, rack)
            for n in ("lower_arm", "upper_arm", "c_hub", "tie_rod"):
                assert parts["wheel"].val().distance(parts[n].val()) > 1.5
            for n in ("lower_arm", "upper_arm", "shock_spring", "c_hub"):
                assert parts["tie_rod"].val().distance(parts[n].val()) >= MOVING


# --- Mating volumes of the front axle module, built from params ---------------

def module_dummy():
    """Ribs, core walls and deck underside of the front axle_module."""
    top, bottom, y = p.MODULE_TOP_Z, p.MODULE_BOTTOM_Z, p.RIB_HALF_Y
    w = p.JOURNAL_D + p.JOURNAL_CLEAR
    out = {}
    for s in (1, -1):
        xs = tuple(sorted((s * p.RIB_X[0], s * p.RIB_X[1])))
        rib = block(xs, (-y, y), (bottom, top))
        for t in (1, -1):
            for (iy, iz), end in ((p.LOWER_INNER, bottom - 1), (p.UPPER_INNER, top + 1)):
                rib = rib.cut(xcyl(w, *xs, t * iy, iz))
                rib = rib.cut(block(xs, (t * iy - w / 2, t * iy + w / 2), tuple(sorted((iz, end)))))
        out[f"rib{s}"] = rib
        wall = block((-22, 22), tuple(sorted((s * p.CORE_WALL_Y[0], s * p.CORE_WALL_Y[1]))), (bottom, top))
        horn = vcyl(32, *p.SERVO_AXIS, 6.3, 18).intersect(
            block((-30, 30), (-30, 30), (0, 20)).cut(block((p.SERVO_AXIS[0], 30), (-30, 30), (0, 20))))
        out[f"wall{s}"] = wall.cut(block(p.RACK_WINDOW_X, (-20, 20), p.RACK_WINDOW_Z)).cut(horn)
        eye = (s * p.SHOCK_UPPER[0], p.SHOCK_UPPER[1])
        for t in (1, -1):
            xs = tuple(sorted((t * p.SHOCK_LUG_GAP / 2, t * (p.SHOCK_LUG_GAP / 2 + p.SHOCK_LUG_T))))
            out[f"lug{s}{t}"] = xcyl(p.SHOCK_EYE_D + 0.1, *xs, *eye)
    e = p.DECK_EDGE_Y
    c = p.SERVO_CLEAR
    deck = block((-22, 22), (-e, e), (top, top + p.DECK_T))
    deck = deck.cut(block((p.SERVO_BODY_X[0] - c, p.SERVO_BODY_X[1] + c),
                          (-p.SERVO_BODY[1] / 2 - c, p.SERVO_BODY[1] / 2 + c), (0, 60)))
    mid = sum(p.SERVO_BODY_X) / 2
    out["deck"] = deck.cut(block((mid - 16.6, mid + 16.6), (-6.5, 6.5), (p.SERVO_EAR_Z, 60)))
    return out


@pytest.mark.parametrize("bump, rack", [
    (-7, p.RACK_OVERTRAVEL), (14, -p.RACK_OVERTRAVEL), (0, 0)])
def test_parts_stay_out_of_the_module(bump, rack):
    bad = {}
    dummy = module_dummy()
    for n, _, s in sus.front_axle(bump, rack):
        if n.split("/")[-1] in INSIDE_WHEEL:
            continue
        for m, d in dummy.items():
            if box_gap(s, d) == 0 and (v := overlap(s, d)) > TOUCH:
                bad[n, m] = round(v, 2)
    assert not bad


@pytest.mark.parametrize("angle", [-40.5, 0, 40.5])
def test_horn_adapter_stays_in_its_space(printed, angle):
    ax, ay = p.SERVO_AXIS
    a = printed["horn_adapter"].rotate((ax, ay, 0), (ax, ay, 1), angle)
    assert overlap(a, vcyl(32, ax, ay, 6.3, 18).union(vcyl(32, ax, ay, p.CARRIER_Z[0], 6.31))) == pytest.approx(
        a.val().Volume(), rel=1e-3)
    assert a.val().BoundingBox().zmax <= p.HORN_ADAPTER_Z[1] + 1e-6


# --- Shock --------------------------------------------------------------------

def shock_at(length, twist=0.0):
    rod, tube = sus._part(sus.shock_rod), sus._part(sus.shock_tube)
    return rod.rotate((0, 0, 0), (0, 0, 1), twist), tube.translate((0, 0, length - p.SHOCK_LEN_DROOP))


def test_shock_has_no_rigid_end_stop_in_overtravel():
    shortest = p.SHOCK_LEN_DROOP - sum(p.SPRING_GAPS) - p.SHOCK_OVERTRAVEL
    for length in (76.0, 70.0, 65.0, shortest):
        assert overlap(*shock_at(length)) < TOUCH, length


def test_droop_stop_holds_the_rod():
    assert overlap(*shock_at(p.SHOCK_LEN_DROOP + 0.6)) > 1


def test_bayonet_goes_together():
    for length in (100, 92, 85, 80, 76, 73.0):       # push in at 90 deg
        assert overlap(*shock_at(length, 90)) < TOUCH, length
    for twist in (60, 30, 0):                        # turn while 3 mm closed
        assert overlap(*shock_at(p.SHOCK_LEN_DROOP - sus.TURN_LIFT, twist)) < TOUCH, twist


def test_rod_passes_through_the_spring():
    spring, rod = sus._part(sus.shock_spring), sus._part(sus.shock_rod)
    for lift in (0, 5, 11, 20, 30, 42):
        ears = rod.intersect(block((-9, 9), (-9, 9), (p.SHOCK_PERCH, 60)))
        assert overlap(spring.translate((0, 0, lift)), ears) < TOUCH, lift


@pytest.mark.parametrize("t", [1.5, 1.55, 2.1, 2.8])
def test_spring_thickness_is_the_only_tuning_number(t):
    assert p.SHOCK_ROD_TIP - sus.tube_mouth(t) >= 5
    for part in (sus.shock_spring(t=t), sus.shock_tube(t=t)):
        assert part.solids().size() == 1 and part.val().isValid()
    s = sus.shock_spring(t=t).val().BoundingBox()
    assert s.zlen == pytest.approx(sum(p.SPRING_GAPS) + 8 * t, abs=1e-3)
    assert s.xlen <= p.SHOCK_ENVELOPE[0] + 0.5
    assert overlap(sus._part(sus.shock_rod), sus.shock_tube(t=t)) < TOUCH


def test_spring_closes_to_the_right_length():
    for closing in (0.5, 5.0, 13.9):
        s = sus.shock_spring(closing=closing)
        assert s.solids().size() == 1
        assert s.val().BoundingBox().zlen == pytest.approx(p.SPRING_FREE - closing, abs=0.01)


# --- Steering -----------------------------------------------------------------

@pytest.mark.parametrize("rel", [-5.0, -2.5, 0, 2.5, 5.0])
def test_servo_saver_travel(rel):
    """The carrier can move 5 mm against the rack before the spring is solid."""
    rack, carrier = sus._part(sus.rack_part), sus._part(sus.peg_carrier).translate((0, rel, 0))
    assert overlap(rack, carrier) < TOUCH
    tie = sus.place_tie_rod(sus._part(sus.tie_rod), sus.solve_pose(0))
    assert overlap(tie, carrier) < TOUCH
    if rel:     # both ends of the spring are held: carrier on one, rack on the other
        spring = sus._part(sus.saver_spring, p.SAVER_T, p.SAVER_PRELOAD)
        assert overlap(spring, carrier) > 1


def test_horn_peg_follows_the_carrier_slot():
    ax, ay = p.SERVO_AXIS
    for rack in (-p.RACK_OVERTRAVEL, -4, 0, 4, p.RACK_OVERTRAVEL):
        horn = sus._part(sus.horn_adapter).rotate((ax, ay, 0), (ax, ay, 1),
                                                  -math.degrees(math.asin(rack / p.HORN_R)))
        carrier = sus._part(sus.peg_carrier)
        assert overlap(horn, carrier.translate((0, rack, 0))) < TOUCH
        assert overlap(horn, carrier.translate((0, rack + 0.6, 0))) > 0.05


@pytest.mark.parametrize("height", p.SERVO_HEIGHTS)
def test_horn_peg_stays_in_for_every_servo_height(height):
    """A shorter SG90 lifts the horn. The peg keeps 2 mm in the carrier and nothing else touches."""
    lift = sus.horn_lift(height)
    ax, ay = p.SERVO_AXIS
    horn, carrier = sus._part(sus.horn_adapter).translate((0, 0, lift)), sus._part(sus.peg_carrier)
    b, c = horn.val().BoundingBox(), carrier.val().BoundingBox()
    top = carrier.intersect(vcyl(8, ax - p.HORN_R, ay, -9, 20)).val().BoundingBox().zmax
    assert top - max(b.zmin, p.CARRIER_Z[0]) >= p.HORN_PEG_MIN
    assert b.zmin > c.zmin
    spring = sus._part(sus.saver_spring, p.SAVER_T, p.SAVER_PRELOAD)
    around = module_dummy() | {
        "servo": sus.servo(height), "carrier": carrier, "spring": spring, "rack": sus._part(sus.rack_part)}
    for rack in (-p.RACK_OVERTRAVEL, 0, p.RACK_OVERTRAVEL):
        h = horn.rotate((ax, ay, 0), (ax, ay, 1), -math.degrees(math.asin(rack / p.HORN_R)))
        for n, s in around.items():
            s = s.translate((0, rack, 0)) if n in ("carrier", "spring", "rack") else s
            v = overlap(h, s)
            assert v < TOUCH, (n, rack, v)


def test_horn_peg_strength():
    """Shortest servo: the peg is a cantilever across the layers. 12 N is the nominal servo at the peg."""
    root = p.HORN_ADAPTER_Z[0] + sus.horn_lift(p.SERVO_HEIGHTS[0])
    low = p.CARRIER_Z[0] + .1 + sus.horn_lift(p.SERVO_HEIGHTS[0])
    arm = root - (low + p.CARRIER_Z[1]) / 2
    assert 12 * arm / (math.pi * p.HORN_PEG_D ** 3 / 32) < 25 / 3


def test_saver_holds_normal_steering_but_not_the_servo():
    """Fresh TPU at the assumed modulus. TPU relaxes, hence the margin over the steering load."""
    rate, hold, solid = springs.saver()
    steering = 2 * (p.MASS_TARGET * 9.81 / 4 * .8 * p.SCRUB * 2) / 18
    servo = 147 / p.HORN_R                                      # 1.5 kg.cm
    assert 9 <= hold <= 11
    assert 1.5 * steering < hold < servo
    assert solid < 2 * servo
    assert p.SAVER_TRAVEL == pytest.approx(5.0)
    assert rate == pytest.approx(2.4, abs=.05)


@pytest.mark.parametrize("t", [1.6, 2.4, 2.9])
def test_saver_pocket_takes_the_tuning_range(monkeypatch, t):
    free = sum(p.SAVER_GAPS) + 2 * len(p.SAVER_GAPS) * t
    monkeypatch.setattr(p, "SAVER_T", t)
    monkeypatch.setattr(p, "SAVER_LEN", free - p.SAVER_PRELOAD)
    rack, spring = sus.rack_part(), sus.saver_spring(t, p.SAVER_PRELOAD)
    assert rack.solids().size() == 1 and rack.val().isValid()
    assert overlap(rack, spring) < TOUCH
    assert p.RACK_HALF_Y - (p.SAVER_LEN / 2 + sus.PRONG_T + p.SAVER_TRAVEL + .4) >= 1.2            # end wall
    assert (p.RACK_X[1] - p.RACK_X[0]) / 2 - (p.SAVER_A + t / 2 + .2) >= .8                        # side wall


# --- Screws and strength ------------------------------------------------------

@pytest.mark.parametrize("length, head_to_thread, thread", [
    (12, p.HUB_FORK_Z[1] - p.PIVOT_Z, 10.0),                               # kingpin
    (30, p.EAR_X[1] + p.EAR_X[0], p.EAR_X[1] - p.EAR_X[0]),                # wishbone to hub
    (20, sus.LUG_NEAR_T + p.SHOCK_LUG_GAP, sus.LUG_FAR_T),                 # shock lower eye
    (12, p.TIE_EYE_T, p.STEER_ARM and 5.0),                                # tie rod in the upright
    (12, p.TIE_EYE_T, sus.TONGUE_Z - p.RACK_Z[0]),                         # tie rod in the rack
])
def test_m3_engagement(length, head_to_thread, thread):
    assert length in p.M3_LENGTHS
    assert min(length - head_to_thread, thread) >= p.M3_MIN_ENGAGE


def test_lower_arm_section_at_the_shock():
    """Plate alone, without the lugs: W = b h^2 / 6 >= 180 mm3."""
    y, dy = p.SHOCK_LOWER[0], 0.1
    cut = sus.lower_arm().intersect(block((-40, 40), (y - dy, y + dy), (-40, -14.95)))
    width = cut.val().Volume() / (2 * dy) / p.ARM_T
    assert width * p.ARM_T ** 2 / 6 >= 180

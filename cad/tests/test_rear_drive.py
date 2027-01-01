"""RWD live rear axle: validity, bed fit, zero interference, kinematics, fasteners & gear presets."""
import itertools
import math
import os
import subprocess
import sys

import cadquery as cq
import pytest
from rc_cad import gears, params as p, rear_drive as rd


def overlap(a, b):
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if (ba.xmax < bb.xmin - 1e-3 or bb.xmax < ba.xmin - 1e-3 or
            ba.ymax < bb.ymin - 1e-3 or bb.ymax < ba.ymin - 1e-3 or
            ba.zmax < bb.zmin - 1e-3 or bb.zmax < ba.zmin - 1e-3):
        return 0.0
    return sum(s.Volume() for s in a.intersect(b).solids().vals())


@pytest.fixture(scope="module")
def printed_parts():
    return {name: fn() for name, fn in rd.PRINTED.items()}


@pytest.fixture(scope="module")
def static_assembly():
    parts = {n: s for n, _, s in rd.rear_axle_parts(bump=0.0, motor_deg=0.0)}
    screws = dict(rd.rear_screws(bump=0.0))
    return parts, screws


@pytest.mark.parametrize("name", rd.PRINTED)
def test_printed_part_is_one_valid_solid(printed_parts, name):
    assert printed_parts[name].solids().size() == 1
    assert printed_parts[name].val().isValid()


@pytest.mark.parametrize("name", rd.PRINTED)
def test_print_pose_fits_a1_mini(printed_parts, name):
    b = rd.PRINT_POSE[name](printed_parts[name]).val().BoundingBox()
    assert b.zmin == pytest.approx(0.0, abs=1e-3)
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT
    assert b.zlen <= p.MAX_PRINT


def test_print_data_is_complete():
    for table in (rd.PRINT_POSE, rd.MATERIAL, rd.QTY):
        assert set(table) == set(rd.PRINTED)


def test_bought_n20_motor_is_valid():
    m = rd.n20_motor()
    assert m.solids().size() == 1
    assert m.val().isValid()
    b = m.val().BoundingBox()
    assert b.ymin == pytest.approx(rd.MOTOR_Y0, abs=0.05)
    assert b.ymax == pytest.approx(rd.MOTOR_Y1 + p.SHAFT_L, abs=0.05)


def test_no_static_interference_between_all_parts_and_screws(static_assembly):
    parts, screws = static_assembly
    all_items = {**parts, **screws}
    bad = {}
    for a, b in itertools.combinations(all_items, 2):
        # Quick AABB reject before OCCT boolean intersection
        ba, bb = all_items[a].val().BoundingBox(), all_items[b].val().BoundingBox()
        if (ba.xmax < bb.xmin - 1e-3 or bb.xmax < ba.xmin - 1e-3 or
                ba.ymax < bb.ymin - 1e-3 or bb.ymax < ba.ymin - 1e-3 or
                ba.zmax < bb.zmin - 1e-3 or bb.zmax < ba.zmin - 1e-3):
            continue
        v = overlap(all_items[a], all_items[b])
        if v > 0.05:
            bad[a, b] = round(v, 3)
    assert not bad, f"Interferences found: {bad}"


def test_driveline_rotates_cleanly_at_multiple_motor_angles():
    """Spinning the motor turns all 3 gears, half-shafts, sleeves & rims without hitting static parts."""
    static_names = ("rear_gearbox_body", "rear_gearbox_cover", "left/rear_trailing_arm_left",
                    "right/rear_trailing_arm_right", "left/rear_bushing", "right/rear_bushing",
                    "left/rear_axle_clip", "right/rear_axle_clip")
    rotating_names = ("gear_stage1_drive", "compound_laygear", "gear_stage2_output",
                      "left/rear_half_shaft_left", "right/rear_half_shaft_right",
                      "left/rear_axle_sleeve", "right/rear_axle_sleeve",
                      "left/rear_rim", "right/rear_rim",
                      "left/rear_hub_washer", "right/rear_hub_washer")
    pitch_deg = 360.0 / p.GEAR_Z_DRIVE
    for k in range(6):
        m_deg = k * pitch_deg / 6.0
        asm = {n: s for n, _, s in rd.rear_axle_parts(bump=0.0, motor_deg=m_deg)}
        for r in rotating_names:
            for st in static_names:
                v = overlap(asm[r], asm[st])
                assert v < 0.05, f"Rotating {r} hits static {st} at motor_deg={m_deg:.2f}: {v:.3f} mm3"
        assert overlap(asm["gear_stage1_drive"], asm["compound_laygear"]) < 1e-3
        assert overlap(asm["compound_laygear"], asm["gear_stage2_output"]) < 1e-3
        assert overlap(asm["n20_motor"], asm["gear_stage1_drive"]) < 1e-3


def test_rear_trailing_arm_kinematics_match_shock_specs():
    droop = rd.solve_rear_pose(-p.REAR_TRAVEL_DROOP)
    static = rd.solve_rear_pose(0.0)
    bump = rd.solve_rear_pose(p.REAR_TRAVEL_BUMP)
    solid = rd.solve_rear_pose(17.8)

    assert droop["shock_len"] == pytest.approx(p.SHOCK_LEN_DROOP, abs=0.05)
    assert static["shock_len"] == pytest.approx(p.SHOCK_LEN_STATIC, abs=0.15)
    assert bump["shock_len"] == pytest.approx(p.SHOCK_LEN_BUMP, abs=0.05)
    assert solid["shock_len"] == pytest.approx(p.SHOCK_LEN_BUMP - p.SHOCK_OVERTRAVEL, abs=0.05)


def test_pod_stays_inside_rear_module_bay_across_full_travel():
    """Gearbox pod must clear rear prow (-26.5), front flange (+51.0), twin spars (|Y|=29) & roofline (+70)."""
    pod = rd.rear_gearbox_body().union(rd.rear_gearbox_cover()).union(rd.n20_motor())
    b_stat = pod.val().BoundingBox()
    assert b_stat.ymin >= p.POD_Y[0] - 0.05
    assert b_stat.ymax <= p.POD_Y[1] + 0.05
    assert max(abs(b_stat.ymin), abs(b_stat.ymax)) < p.REAR_BRIDGE_Y[0] - 10.0
    assert b_stat.zmin >= -13.1             # >= 36.9 mm static ground clearance on 100 mm tires

    for bump in (-p.REAR_TRAVEL_DROOP, 0.0, p.REAR_TRAVEL_BUMP, 17.8):
        posed = rd.place_on_rear_axle(pod, bump)
        b = posed.val().BoundingBox()
        assert b.xmin > p.REAR_PROW_X[1] + 1.5, f"Pod hits rear prow at bump={bump}: xmin={b.xmin:.2f}"
        assert b.xmax < p.REAR_TUB_FACE_X - p.REAR_FLANGE_T - 0.5, f"Pod hits front flange at bump={bump}: xmax={b.xmax:.2f}"
        if bump <= p.REAR_TRAVEL_BUMP:
            assert b.zmax < p.REAR_HOOP_TOP_Z - 2.0, f"Pod exceeds roof at bump={bump}: zmax={b.zmax:.2f}"


def test_lower_shock_eye_clears_trailing_arm_clevis_across_travel():
    """Shock rod lower eye (D=9.5, W=6.0) + perch neck must swing clear of the clevis from droop to bump."""
    arm = rd.rear_trailing_arm_left()
    sx, sy, sz = p.REAR_SHOCK_LOWER
    ux, uy, uz = p.REAR_SHOCK_UPPER
    for bump in (-p.REAR_TRAVEL_DROOP, 0.0, p.REAR_TRAVEL_BUMP):
        pose = rd.solve_rear_pose(bump)
        lx, lz = pose["shock_lower"]
        # Angle of shock vector from +Z in XZ plane
        ang_world = math.degrees(math.atan2(ux - lx, uz - lz))
        # Relative to the trailing arm (which rotated CCW by arm_deg -> clockwise tilt in +Z is -arm_deg)
        ang_rel = ang_world + pose["arm_deg"]
        # Build a realistic lower shock eye + neck envelope in static arm frame
        eye = gears.cyl(p.SHOCK_EYE_D, sy - p.SHOCK_EYE_W / 2.0, sy + p.SHOCK_EYE_W / 2.0, x=sx, z=sz)
        neck = gears.block((sx - 3.2, sx + 3.2), (sy - p.SHOCK_EYE_W / 2.0, sy + p.SHOCK_EYE_W / 2.0),
                           (sz, sz + p.SHOCK_PERCH))
        rod_env = eye.union(neck).rotate((sx, sy, sz), (sx, sy + 1.0, sz), ang_rel)
        assert overlap(arm, rod_env) < 0.01, f"Shock eye hits trailing arm clevis at bump={bump}"


def test_screw_lengths_and_minimum_thread_engagement():
    """Every screw uses only M3_LENGTHS (12, 20, 30) and achieves >= M3_MIN_ENGAGE in plastic."""
    screws = dict(rd.rear_screws(0.0))
    for name in screws:
        assert "M3x" in name, f"Non-M3 fastener found: {name}"
        ln = float(name.split("M3x")[1].split("_")[0])
        assert ln in p.M3_LENGTHS, f"Non-standard M3 length {ln} in {name}"

    # Verify engagement lengths mathematically:
    # 1. Layshaft M3x30: seat +16.35 -> tip -13.65, enters solid boss at -1.80 -> 11.85 mm
    assert (-1.80) - (p.POD_COVER_Y[1] - 30.0) >= p.M3_MIN_ENGAGE
    # 2. Cover M3x12: seat +16.35 -> tip +4.35, enters body at +13.95 -> 9.60 mm
    assert p.STAGE2_CAVITY_Y[1] - (p.POD_COVER_Y[1] - 12.0) >= p.M3_MIN_ENGAGE
    # 3. Flange M3x20: seat +-21.5 -> tip +-1.5, enters body at +13.95 / -16.30 -> >= 12.45 mm
    assert p.STAGE2_CAVITY_Y[1] - (rd.FLANGE_SEAT_Y - 20.0) >= p.M3_MIN_ENGAGE
    # 4. Wheel M3x20: seat +113.5 -> tip +93.5, enters half-shaft at +108.35 -> 14.85 mm
    assert p.REAR_HUB_Y[1] - (rd.HALF_TRACK + rd.WASHER_Y1 - 20.0) >= p.M3_MIN_ENGAGE
    # 5. Shock lower M3x20: seat 58.7 -> tip 38.7, enters inboard lug at 46.8 -> 8.10 mm
    assert (p.REAR_ARM_Y - p.SHOCK_LUG_GAP / 2.0) - (rd.SHOCK_SEAT_Y - 20.0) >= p.M3_MIN_ENGAGE


def test_half_shaft_spool_and_wheel_hex_engagement(static_assembly):
    """Both half-shafts lock into the output spool and into their rear rims."""
    parts, _ = static_assembly
    # Half-shafts must engage >= 5.9 mm each into gear_stage2_output
    b_l = parts["left/rear_half_shaft_left"].val().BoundingBox()
    b_r = parts["right/rear_half_shaft_right"].val().BoundingBox()
    assert p.REAR_SPOOL_Y[1] - b_l.ymin >= 5.9
    assert b_r.ymax - p.REAR_SPOOL_Y[0] >= 5.9
    # Rotating half-shaft relative to spool or rim must cause immediate hex interference (torque lock)
    spool = parts["gear_stage2_output"]
    assert overlap(gears.rot_y_ccw(parts["left/rear_half_shaft_left"], 15.0), spool) > 2.0
    assert overlap(gears.rot_y_ccw(parts["right/rear_half_shaft_right"], 15.0), spool) > 2.0
    assert overlap(gears.rot_y_ccw(parts["left/rear_half_shaft_left"], 15.0), parts["left/rear_rim"]) > 5.0
    # Positive axial retention: pulling either half-shaft outward must catch on its orange rear_axle_clip!
    assert overlap(parts["left/rear_half_shaft_left"].translate((0.0, 2.0, 0.0)), parts["left/rear_axle_clip"]) > 2.0
    assert overlap(parts["right/rear_half_shaft_right"].translate((0.0, -2.0, 0.0)), parts["right/rear_axle_clip"]) > 2.0
    assert overlap(parts["left/rear_axle_clip"].translate((0.0, 1.0, 0.0)), parts["left/rear_trailing_arm_left"]) > 2.0
    assert overlap(parts["right/rear_axle_clip"].translate((0.0, -1.0, 0.0)), parts["right/rear_trailing_arm_right"]) > 2.0


def test_motor_slides_into_pocket_without_cover():
    """With the cover and Stage 1 gear removed, the N20 motor slides cleanly along +u out of its pocket."""
    body = rd.rear_gearbox_body()
    motor = rd.n20_motor()
    th = math.radians(p.MOTOR_TILT_DEG)
    ux, uz = math.cos(th), math.sin(th)
    for dist in (0.5, 2.0, 5.0, 10.0, 20.0, 35.0):
        moved = motor.translate((dist * ux, 0.0, dist * uz))
        assert overlap(body, moved) < 0.02, f"Motor blocked at slide dist={dist} mm"


@pytest.mark.parametrize("preset", ["30x18", "34x14"])
def test_rear_drive_works_with_alternate_gear_presets(preset):
    """Verify 30x18 (torque) and 34x14 (speed) presets fit the exact same gearbox housing cleanly."""
    if os.environ.get("RC_GEAR") == preset:
        pytest.skip(f"Already running under RC_GEAR={preset}")
    if os.environ.get("RC_GEAR_SUBPROC") == "1":
        pytest.skip("Subprocess preset test")
    env = os.environ | {"RC_GEAR": preset, "RC_GEAR_SUBPROC": "1"}
    r = subprocess.run(
        [sys.executable, "-m", "pytest", "-q", "-x", "-k", "test_no_static_interference or test_driveline_rotates",
         __file__],
        env=env,
        cwd=os.path.dirname(os.path.dirname(__file__)),
        capture_output=True,
        text=True,
    )
    assert r.returncode == 0, r.stdout[-2000:] + "\n" + r.stderr[-1000:]

"""Involute spur gears: validity, printability, backlash, phasing, and all RC_GEAR presets."""
import math
import os
import subprocess
import sys

import pytest
from rc_cad import gears, params as p


def overlap(a, b):
    return sum(s.Volume() for s in a.intersect(b).solids().vals())


@pytest.fixture(scope="module")
def gear_parts():
    return {name: fn() for name, fn in gears.PRINTED.items()}


@pytest.mark.parametrize("name", gears.PRINTED)
def test_gear_part_is_one_valid_solid(gear_parts, name):
    assert gear_parts[name].solids().size() == 1
    assert gear_parts[name].val().isValid()


@pytest.mark.parametrize("name", gears.PRINTED)
def test_gear_print_pose_fits_a1_mini(gear_parts, name):
    b = gears.PRINT_POSE[name](gear_parts[name]).val().BoundingBox()
    assert b.zmin == pytest.approx(0.0, abs=1e-3)
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT
    assert b.zlen <= p.MAX_PRINT


def test_gear_print_tables_are_complete():
    for table in (gears.PRINT_POSE, gears.MATERIAL, gears.QTY):
        assert set(table) == set(gears.PRINTED)


def test_center_distance_and_ratio_invariants():
    assert math.dist(p.AXLE_SHAFT_XZ, p.LAYSHAFT_XZ) == pytest.approx(p.GEAR_CENTER_DIST, abs=1e-6)
    assert math.dist(p.LAYSHAFT_XZ, p.MOTOR_SHAFT_XZ) == pytest.approx(p.GEAR_CENTER_DIST, abs=1e-6)
    for name, (zd, zn, xd, xn) in p.GEAR_PRESETS.items():
        assert zd + zn == p.GEAR_Z_SUM, name
        assert xd + xn == pytest.approx(0.0, abs=1e-9), name


def test_stage1_and_stage2_mesh_across_rotation_angles(gear_parts):
    """Both stages mesh with ZERO overlap across 8 rotation angles of a full tooth pitch."""
    g1_base = gear_parts["gear_stage1_drive"]
    lay_base = gear_parts["compound_laygear"]
    g2_base = gear_parts["gear_stage2_output"]
    ox, oz = p.AXLE_SHAFT_XZ
    lx, lz = p.LAYSHAFT_XZ
    mx, mz = p.MOTOR_SHAFT_XZ

    pitch_deg = 360.0 / p.GEAR_Z_DRIVE
    for k in range(8):
        m_deg = k * pitch_deg / 8.0
        l_deg = gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.MOTOR_SHAFT_XZ, p.LAYSHAFT_XZ, m_deg)
        o_deg = gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.LAYSHAFT_XZ, p.AXLE_SHAFT_XZ, l_deg)

        g1 = gears.rot_y_ccw(g1_base, m_deg).translate((mx, 0.0, mz))
        lay = gears.rot_y_ccw(lay_base, l_deg).translate((lx, 0.0, lz))
        g2 = gears.rot_y_ccw(g2_base, o_deg).translate((ox, 0.0, oz))

        assert overlap(g1, lay) < 1e-4, f"Stage 1 overlap at k={k}, m_deg={m_deg:.2f}"
        assert overlap(lay, g2) < 1e-4, f"Stage 2 overlap at k={k}, m_deg={m_deg:.2f}"
        assert overlap(g1, g2) < 1e-4, f"Stage 1/2 cross-stage overlap at k={k}"


def test_gears_engage_torque_beyond_backlash(gear_parts):
    """Rotating driven gear past circular backlash must produce positive tooth contact."""
    g1_base = gear_parts["gear_stage1_drive"]
    lay_base = gear_parts["compound_laygear"]
    g2_base = gear_parts["gear_stage2_output"]
    ox, oz = p.AXLE_SHAFT_XZ
    lx, lz = p.LAYSHAFT_XZ
    mx, mz = p.MOTOR_SHAFT_XZ

    l_deg = gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.MOTOR_SHAFT_XZ, p.LAYSHAFT_XZ, 0.0)
    o_deg = gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.LAYSHAFT_XZ, p.AXLE_SHAFT_XZ, l_deg)

    rp_driven = gears.pitch_radius(p.GEAR_Z_DRIVEN)
    # Angular backlash on driven gear is GEAR_BACKLASH / rp_driven; 0.4x must still clear, +3 deg must engage!
    backlash_deg = math.degrees(p.GEAR_BACKLASH / rp_driven)

    g1 = g1_base.translate((mx, 0.0, mz))
    lay_clear = gears.rot_y_ccw(lay_base, l_deg + 0.35 * backlash_deg).translate((lx, 0.0, lz))
    lay_hit = gears.rot_y_ccw(lay_base, l_deg + backlash_deg + 2.5).translate((lx, 0.0, lz))
    assert overlap(g1, lay_clear) < 1e-4
    assert overlap(g1, lay_hit) > 1.0

    lay = gears.rot_y_ccw(lay_base, l_deg).translate((lx, 0.0, lz))
    g2_clear = gears.rot_y_ccw(g2_base, o_deg + 0.35 * backlash_deg).translate((ox, 0.0, oz))
    g2_hit = gears.rot_y_ccw(g2_base, o_deg + backlash_deg + 2.5).translate((ox, 0.0, oz))
    assert overlap(lay, g2_clear) < 1e-4
    assert overlap(lay, g2_hit) > 1.0


def test_stage1_hub_d_shaft_engagement_and_output_spool_wall(gear_parts):
    b1 = gear_parts["gear_stage1_drive"].val().BoundingBox()
    assert b1.ymin == pytest.approx(p.STAGE1_Y[0], abs=0.05)
    assert b1.ymax == pytest.approx(p.MOTOR_BODY_Y[1] + p.SHAFT_L, abs=0.05)
    assert b1.ymax - b1.ymin == pytest.approx(7.75, abs=0.05)

    b2 = gear_parts["gear_stage2_output"].val().BoundingBox()
    assert b2.ymin == pytest.approx(p.REAR_SPOOL_Y[0], abs=0.05)
    assert b2.ymax == pytest.approx(p.REAR_SPOOL_Y[1], abs=0.05)
    hex_r_circ = ((p.REAR_AXLE_HEX_AF + 2.0 * p.REAR_AXLE_HEX_CLEAR) / 2.0) / math.cos(math.pi / 6.0)
    rf = gears.root_radius(p.GEAR_Z_DRIVEN, p.GEAR_X_DRIVEN)
    assert min(rf, p.REAR_SPOOL_OD / 2.0) - hex_r_circ >= 1.70


@pytest.mark.parametrize("preset", ["30x18", "34x14"])
def test_all_gear_presets_build_and_mesh(preset):
    """Run the full gear test suite in fresh processes for torque (30x18) and speed (34x14) presets."""
    if os.environ.get("RC_GEAR") == preset:
        pytest.skip(f"Already running under RC_GEAR={preset}")
    if os.environ.get("RC_GEAR_SUBPROC") == "1":
        pytest.skip("Subprocess preset test")
    env = os.environ | {"RC_GEAR": preset, "RC_GEAR_SUBPROC": "1"}
    r = subprocess.run(
        [sys.executable, "-m", "pytest", "-q", "-x", __file__],
        env=env,
        cwd=os.path.dirname(os.path.dirname(__file__)),
        capture_output=True,
        text=True,
    )
    assert r.returncode == 0, r.stdout[-2000:] + "\n" + r.stderr[-1000:]

"""Whole-car assembly of the real parts, plus envelopes for the bought ones. Car frame, see params.py."""
import math

from . import chassis, front_corner as fc, gears, params as p, rear_drive as rd, suspension as sus
from .front_corner import block, cyl, turn, vcyl
from .suspension import xcyl

PRINTED = {**fc.PRINTED, **sus.PRINTED, **gears.PRINTED, **rd.PRINTED, **chassis.PRINTED}
PRINT_POSE = {**fc.PRINT_POSE, **sus.PRINT_POSE, **gears.PRINT_POSE, **rd.PRINT_POSE, **chassis.PRINT_POSE}
MATERIAL = {**fc.MATERIAL, **sus.MATERIAL, **gears.MATERIAL, **rd.MATERIAL, **chassis.MATERIAL}
QTY = {**fc.QTY, **sus.QTY, **gears.QTY, **rd.QTY, **chassis.QTY}
# Printed for testing only; not on the car.
FIXTURES = (
    "bench_fork",
    "coupon_bearing",
    "coupon_screw",
    "coupon_pivot",
    "coupon_spring",
    "coupon_saver",
    "coupon_gear_mesh",
)

# Electronics envelopes by name; anything else keeps the colour given by its module.
BOUGHT_COLOUR = {
    "battery": "black",
    "esp32": "pcb",
    "driver_1": "pcb",
    "bms": "pcb",
    "buck_3v": "module",
    "buck_5v": "module",
    "battery_wires_front": "orange",
    "battery_wires_rear": "orange",
    "capacitor": "metal",
    "fuse": "module",
    "switch": "black",
}

M3_CORE = 2.5           # shanks are drawn at core diameter, so they fit the pilot holes


# --- Screws ---------------------------------------------------------------------

def _screw(length, axis, seat, at, core=M3_CORE, head=(p.M3_HEAD_D, p.M3_HEAD_H)):
    """axis: 'x', 'y' or 'z' with a sign = direction from head to tip. seat = position on that axis."""
    sign, ax = (-1 if axis[0] == "-" else 1), axis[-1]
    tip, top = sorted((seat, seat + sign * length)), sorted((seat, seat - sign * head[1]))
    make = {
        "x": lambda d, r: xcyl(d, *r, *at),
        "y": lambda d, r: cyl(d, *r, x=at[0], z=at[1]),
        "z": lambda d, r: vcyl(d, *at, *r),
    }[ax]
    return make(core, tip).union(make(head[0], top))


def _front_wheel_screws():
    """Corner frame: 1x M3x12 spindle_cap center screw + 3x M3x12 front_hub_cap screws."""
    spindle_seat = p.FRONT_BRG_Y1 + p.FRONT_SPINDLE_CAP_T
    out = [("screw_M3x12_spindle", _screw(12, "-y", spindle_seat, (0, 0)))]
    cap_seat = p.FRONT_HOUSING_Y1 + p.FRONT_PLATE_T
    out += [
        (f"screw_M3x12_hub_cap{i}", turn(_screw(12, "-y", cap_seat, (p.FRONT_PLATE_SCREW_R, 0)), a))
        for i, a in enumerate(fc.SCREW_DEG)
    ]
    return out


def front_screws(bump=0.0, rack=0.0):
    """Every screw of the front axle, in the front axle frame: [(name, solid)]. 100% M3."""
    out = []
    for side, tag in ((1, "left"), (-1, "right")):
        pose = sus.solve_pose(bump, side * rack)

        def add(name, s):
            out.append((f"{tag}/{name}", s))

        for n, s in _front_wheel_screws():
            add(n, sus.place_corner(s, pose, side))
        ax, ay = p.STEER_ARM
        # The right upright is turned over, so its tie rod screw enters from the other end of the hole.
        z = p.TIE_OUTER[2] + p.TIE_EYE_T / 2
        add("screw_M3x12_tie_outer", sus.place_corner(
            _screw(12, f"{'-' if side > 0 else ''}z", side * z, (ax, ay)), pose, side))
        x, y, z = p.TIE_INNER
        add("screw_M3x12_tie_inner",
            _screw(12, "-z", z + p.TIE_EYE_T / 2, (x, side * y)).translate((0, rack, 0)))
        for i, s in enumerate((1, -1)):
            k = _screw(12, f"{'-' if s > 0 else ''}z", s * p.HUB_FORK_Z[1], (0, p.PIVOT_Y))
            add(f"screw_M3x12_kingpin{i}", sus.place_hub(k, pose, side))
        for n, inner, outer in (("lower", p.LOWER_INNER, p.LOWER_OUTER),
                                ("upper", p.UPPER_INNER, p.UPPER_OUTER)):
            k = sus.rot_x(_screw(30, "x", -p.EAR_X[1], outer), pose[n + "_deg"], *inner)
            add(f"screw_M3x30_{n}_pin", sus.mirrored(k) if side < 0 else k)
        seat = -p.SHOCK_LUG_GAP / 2 - p.SHOCK_LUG_T
        k = sus.rot_x(_screw(20, "x", seat, p.SHOCK_LOWER), pose["lower_deg"], *p.LOWER_INNER)
        add("screw_M3x20_shock_lower", sus.mirrored(k) if side < 0 else k)
        y, z = p.SHOCK_UPPER
        add("screw_M3x20_shock_upper", _screw(20, "x", seat, (side * y, z)))

    sink, (dx, dy) = chassis.HEAD_SINK, chassis.DECK_SCREW
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        out.append((f"screw_M3x12_deck{i}", _screw(12, "-z", chassis.DECK_Z1 - sink, (sx * dx, sy * dy))))
    for i, s in enumerate((1, -1)):
        out.append((f"screw_M3x12_skid{i}", _screw(12, "z", p.MODULE_BOTTOM_Z - p.SKID_T + sink, (s * dx, 0))))
        out.append((f"screw_M3x12_lid{i}", _screw(12, "-z", chassis.LID_SEAT_Z,
                                                  (chassis.LID_X, s * chassis.LID_SCREW_Y))))
    out.append(("screw_M3x12_lock", _screw(12, "z", p.MODULE_BOTTOM_Z + sink, (chassis.LOCK_X, 0))))
    return out


def rear_screws(bump=0.0):
    """Every screw of the rear live axle and rear chassis module, in the rear frame: [(name, solid)]. 100% M3."""
    out = list(rd.rear_screws(bump))
    sink = chassis.HEAD_SINK

    # 4x M3x12 rear_shock_deck -> rear_module
    for i, (dx, sy) in enumerate((x, y) for x in chassis.REAR_DECK_SCREW_X for y in (1, -1)):
        out.append((f"screw_M3x12_deck{i}",
                    _screw(12, "-z", chassis.REAR_DECK_TOP_Z - sink, (dx, sy * chassis.REAR_DECK_SCREW_Y))))
    # 2x M3x12 rear_skid_plate -> rear_module, 2x M3x12 rear_bumper_clip -> rear_module
    for i, sy in enumerate((1, -1)):
        out.append((f"screw_M3x12_skid{i}",
                    _screw(12, "z", p.MODULE_BOTTOM_Z - p.SKID_T + sink,
                           (chassis.REAR_SKID_SCREW[0], sy * chassis.REAR_SKID_SCREW[1]))))
        out.append((f"screw_M3x12_clip{i}",
                    _screw(12, "z", p.MODULE_BOTTOM_Z - p.SKID_T + sink,
                           (chassis.REAR_CLIP_SCREW[0], sy * chassis.REAR_CLIP_SCREW[1]))))
    # 1x M3x12 rear_module -> tub lock
    out.append(("screw_M3x12_lock",
                _screw(12, "z", p.MODULE_BOTTOM_Z + sink, (chassis.REAR_LOCK_X, 0))))

    # 2x M3x20 trailing-arm pivot bolts & 2x M3x20 rear upper shock bolts (all Y-axis, heads outboard)
    px, pz = p.REAR_PIVOT_XZ
    ux, _, uz = p.REAR_SHOCK_UPPER
    for side, tag in ((1, "left"), (-1, "right")):
        ax = "-y" if side > 0 else "y"
        out.append((f"{tag}/screw_M3x20_pivot",
                    _screw(20, ax, side * chassis.REAR_CLEVIS_SEAT_Y, (px, pz))))
        out.append((f"{tag}/screw_M3x20_shock_upper",
                    _screw(20, ax, side * chassis.REAR_SHOCK_SEAT_Y, (ux, uz))))
    return out


# --- Assembly -------------------------------------------------------------------

def _esp32(env):
    """Board, antenna module and two USB-C ports, inside the envelope; the ports face the slot in the tub."""
    b = env.val().BoundingBox()
    zb, x = b.zmin + 5.5, (b.xmin + b.xmax) / 2
    pcb = block((b.xmin, b.xmax), (b.ymin, b.ymax - 5), (zb, zb + 1.6))
    for x0 in (b.xmin + .6, b.xmax - 3.1):      # pin headers
        pcb = pcb.union(block((x0, x0 + 2.5), (b.ymin + 4, b.ymax - 9), (b.zmin, zb + .1)))
    can = block((x - 9, x + 9), (b.ymax - 25, b.ymax - 6), (zb + 1.6, zb + 4.8))
    usb = None
    for dx in (-6.5, 6.5):
        u = block((x + dx - 4.5, x + dx + 4.5), (b.ymin, b.ymin + 7.3), (zb + 1.6, zb + 4.8)).edges("|Y").fillet(1.4)
        usb = u if usb is None else usb.union(u)
    ant = block((x - 9, x + 9), (b.ymax - 6, b.ymax), (zb + 1.6, zb + 2.4))
    return [("esp32", "pcb", pcb.union(ant)), ("esp32_module", "metal", can), ("esp32_usb", "metal", usb)]


def _battery():
    """Open-top holder with four cells, inside the nominal holder envelope."""
    (bx, by, bz), z0 = p.BATTERY, chassis.FLOOR_Z
    d = 18.4
    tray = block((-bx / 2, bx / 2), (-by / 2, by / 2), (z0, z0 + 15.0))
    zc, cells, slots = z0 + bz - d / 2, None, None
    for y in p.BATTERY_CELL_Y:
        c = xcyl(d, -32.5, 32.5, y, zc)
        s = xcyl(d + .4, -37.5, 37.5, y, zc)
        cells = c if cells is None else cells.union(c)
        slots = s if slots is None else slots.union(s)
    return [("battery_holder", "black", tray.cut(slots)), ("cells", "cell", cells)]


_SHARED_CACHE = {}


def _shared_part(name):
    if name not in _SHARED_CACHE:
        _SHARED_CACHE[name] = fc.PRINTED[name]()
    return _SHARED_CACHE[name]


def _rear_out_deg(motor_deg=0.0):
    lay_deg = gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.MOTOR_SHAFT_XZ, p.LAYSHAFT_XZ, motor_deg)
    return gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.LAYSHAFT_XZ, p.AXLE_SHAFT_XZ, lay_deg)


def rear_wheel_sweep():
    """Swept volume of rear_rim, rear_hub_washer, tire and rim_ring at any spin angle (corner frame)."""
    return fc.wheel_sweep().union(cyl(p.REAR_RIM_HOUSING_OD, p.REAR_RIM_HUB_Y[0], p.REAR_RIM_HUB_Y[1]))


def rear_axle_assembly(bump=0.0, bought=True, gearbox_cover=True, motor_deg=0.0):
    """Complete rear axle (live axle, gearbox, shocks, rear wheels, rear chassis, screws) in the rear frame."""
    items = list(rd.rear_axle_parts(bump=bump, motor_deg=motor_deg))
    out_deg = _rear_out_deg(motor_deg)
    for n in ("tire", "rim_ring"):
        part = _shared_part(n)
        col = fc.MATERIAL[n][1]
        left_s = rd.place_on_rear_axle(
            gears.rot_y_ccw(part.translate((0.0, rd.HALF_TRACK, 0.0)), out_deg), bump)
        right_s = rd.place_on_rear_axle(
            gears.rot_y_ccw(
                part.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 180.0).translate((0.0, -rd.HALF_TRACK, 0.0)),
                out_deg),
            bump)
        items.append((f"left/{n}", col, left_s))
        items.append((f"right/{n}", col, right_s))
    items += sus.rear_shocks(bump)
    for n in chassis.axle_parts("rear"):
        s = chassis.PRINTED[n]()
        if n == "bumper":
            s = s.rotate((0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 180.0)
        items.append((n, chassis.MATERIAL[n][1], s))
    if bought:
        items += [(n, "screw", s) for n, s in rear_screws(bump)]
    else:
        items = [i for i in items if base(i[0]) != "n20_motor"]
    if not gearbox_cover:
        items = [i for i in items if base(i[0]) != "rear_gearbox_cover"
                 and not base(i[0]).startswith("screw_M3x12_cover")]
    return items


def build(bump=0.0, rack=0.0, rear_bump=None, shell=True, bought=True, detail=True,
          gearbox_cover=True, motor_deg=0.0):
    """[(name, colour, shape)] in the car frame. rack = -7.8 steers 25 deg to the left.

    detail=False keeps the plain electronics envelopes, for interference checks.
    gearbox_cover=False hides the rear gearbox cover (and its 4 perimeter screws) to reveal the step-up gears.
    """
    out = []

    # Front axle (front axle frame -> car frame)
    front_items = list(sus.front_axle(bump, rack))
    front_items += [(n, chassis.MATERIAL[n][1], chassis.PRINTED[n]()) for n in chassis.axle_parts("front")]
    if bought:
        front_items += [(n, "screw", s) for n, s in front_screws(bump, rack)]
    else:
        front_items = [i for i in front_items if base(i[0]) not in ("bearing_6804", "servo")]
    for n, c, s in front_items:
        out.append((f"front/{n}", c, chassis.to_axle(s, "front")))

    # Rear live axle (rear frame -> car frame; no 180-deg flip, +X is forward in both frames)
    rb = bump if rear_bump is None else rear_bump
    for n, c, s in rear_axle_assembly(rb, bought=bought, gearbox_cover=gearbox_cover, motor_deg=motor_deg):
        out.append((f"rear/{n}", c, chassis.to_axle(s, "rear")))

    # Central tub, shell, sleds, battery strap
    out += [
        (n, chassis.MATERIAL[n][1], f())
        for n, f in chassis.PRINTED.items()
        if n not in chassis.AXLE_PARTS and (shell or n != "shell")
    ]
    for n, _, s in chassis.electronics() if bought else ():
        if detail and n in ("battery", "esp32"):
            out += _battery() if n == "battery" else _esp32(s)
        elif not (detail and n.startswith("battery_wires")):    # an envelope, not a part
            out.append((n, BOUGHT_COLOUR[n], s))
    return out


def base(name):
    return name.split("/")[-1]


# --- Exploded view ----------------------------------------------------------------

_FRONT_WHEEL_OUT = {
    "front_upright": 28,
    "bearing_6804": 54,
    "spindle_cap": 74,
    "tire": 106,
    "front_rim": 140,
    "front_hub_cap": 172,
    "rim_ring": 198,
}
_FRONT_AXLE = {
    "front_module": (0, 0),
    "front_skid_plate": (0, -34),
    "front_shock_deck": (0, 66),
    "servo": (0, 104),
    "servo_lid": (0, 132),
    "bumper": (44, 0),
    "horn_adapter": (0, 50),
    "peg_carrier": (0, 40),
    "rack": (0, 24),
    "saver_spring": (0, 32),
}
_FRONT_ARMS = {
    "c_hub": (58, 0),
    "lower_arm": (32, -16),
    "upper_arm": (32, 20),
    "tie_rod": (32, 4),
    "shock_rod": (46, 26),
    "shock_spring": (46, 62),
    "shock_tube": (46, 98),
}
_REAR_CHASSIS = {
    "rear_module": (0, 0, 0),
    "rear_skid_plate": (0, 0, -34),
    "rear_bumper_clip": (0, 0, -34),
    "bumper": (-44, 0, 0),
    "rear_shock_deck": (0, 0, 68),
}
# Rear gearbox pod & left drivetrain drop slightly (-24 in Z) and fan cleanly along +Y so every gear is visible.
_REAR_DRIVE = {
    "n20_motor": (18, -34, -24),
    "rear_gearbox_body": (0, -8, -24),
    "gear_stage1_drive": (0, 18, -24),
    "compound_laygear": (0, 40, -24),
    "gear_stage2_output": (0, 62, -24),
    "rear_gearbox_cover": (0, 96, -24),
    "rear_trailing_arm_left": (0, 118, -24),
    "rear_axle_clip": (-28, 128, -24),
    "rear_bushing": (0, 140, -24),
    "rear_axle_sleeve": (0, 160, -24),
    "rear_half_shaft_left": (0, 180, -24),
    "tire": (0, 212, -24),
    "rear_rim": (0, 244, -24),
    "rear_hub_washer": (0, 270, -24),
    "rim_ring": (0, 292, -24),
}
_REAR_SHOCK_LEFT = {
    "shock_rod": (0, 46, 26),
    "shock_spring": (0, 46, 62),
    "shock_tube": (0, 46, 98),
}
_CENTRE = {
    "shell": 118,
    "battery_strap": 84,
    "cells": 60,
    "battery_holder": 38,
    "battery": 38,
    "signal_sled": 34,
    "driver_1": 34,
    "esp32": 58,
    "esp32_module": 58,
    "esp32_usb": 58,
    "tub": 0,
}
FRONT_OUT, REAR_OUT, RIGHT_OUT = 85, 85, 48
# Screws that would hang in the air once their second part is taken away.
LOOSE = (
    "screw_M3x20_shock_upper",
    "screw_M3x12_tie_inner",
    "screw_M3x12_lock",
    "screw_M3x20_pivot",
)


def explode(name):
    """Offset (x, y, z) in the exploded view; None hides the part.

    Showcases BOTH the front left 6804 free-wheel corner coming apart AND the rear live-axle
    2-stage step-up gearbox opening up (cover lifted, gears, motor, half-shafts & wheel fanned out).
    Right-hand corners stay whole as reference units.
    """
    n = base(name)
    if n.startswith("screw"):
        if n in LOOSE:
            return None
        if "/right/" not in name:
            return None
    if name.startswith("front/"):
        if "/right/" in name:
            return (FRONT_OUT, -RIGHT_OUT, 0)
        if n in _FRONT_AXLE:
            return (FRONT_OUT + _FRONT_AXLE[n][0], 0, _FRONT_AXLE[n][1])
        if n in _FRONT_WHEEL_OUT:
            return (FRONT_OUT, 34 + _FRONT_WHEEL_OUT[n], 0)
        if n in _FRONT_ARMS:
            return (FRONT_OUT, *_FRONT_ARMS[n])
        return (FRONT_OUT, 0, 0)
    if name.startswith("rear/"):
        if "/right/" in name:
            return (-REAR_OUT, -RIGHT_OUT, -24 if n not in _REAR_SHOCK_LEFT else 26)
        if n in _REAR_CHASSIS:
            dx, dy, dz = _REAR_CHASSIS[n]
            return (-REAR_OUT + dx, dy, dz)
        if n in _REAR_DRIVE:
            dx, dy, dz = _REAR_DRIVE[n]
            return (-REAR_OUT + dx, dy, dz)
        if n in _REAR_SHOCK_LEFT:
            dx, dy, dz = _REAR_SHOCK_LEFT[n]
            return (-REAR_OUT + dx, dy, dz)
        return (-REAR_OUT, 0, 0)
    return (0, 0, _CENTRE.get(n, 34))           # the rear power bay lifts out with its sled


# --- Mass estimate ------------------------------------------------------------------

DENSITY = {"PETG": 1.27, "TPU": 1.21}                   # g/cm3
# Print settings: skin in mm (3 or 2 walls of 0.4 mm with matching top and bottom) and infill.
STRUCTURAL, LIGHT = (1.2, .15), (.8, .10)
LIGHT_PARTS = ("tire", "rim_ring", "shell", "bumper", "servo_lid", "signal_sled", "power_sled")
SOLID = (
    "shock_spring",
    "saver_spring",
    "shock_rod",
    "tie_rod",
    "spindle_cap",
    "gear_stage1_drive",
    "compound_laygear",
    "gear_stage2_output",
    "rear_half_shaft_left",
    "rear_half_shaft_right",
    "rear_axle_sleeve",
    "rear_bushing",
    "rear_axle_clip",
    "rear_hub_washer",
)
# Bought parts, g: 4x 18650 + holder, 1x 1218 right-angle N20, 2x 6804Z bearings (~32 g), 1x SG90,
# 1x ESP32-S3 + 1x DRV8833 + 4S BMS + 2x bucks + wiring/cap/fuse/switch.
BOUGHT_G = {
    "cells": 195,
    "holder": 30,
    "n20_motor": 14,
    "bearings_6804": 32,
    "servo": 9,
    "boards, bucks, BMS": 55,
    "wiring, fuse, switch": 30,
}


def printed_mass(name):
    """Grams for one part: a solid skin plus infill. A slicer will give a better number."""
    s, rho = PRINTED[name]().val(), DENSITY[MATERIAL[name][0]] / 1000
    v = s.Volume()
    skin, infill = LIGHT if name in LIGHT_PARTS else STRUCTURAL
    core = 0.0 if name in SOLID else max(0.0, v - s.Area() * skin)
    return rho * (v - core * (1 - infill))


def screw_mass():
    """All M3 screws across front and rear axles, steel, scaled from core to mean thread diameter."""
    g = 0.0
    for n, s in front_screws() + rear_screws():
        ln = float(n.split("x")[1].split("_")[0])
        mean = 3.0 - 0.3
        g += (s.val().Volume() + math.pi / 4 * (mean ** 2 - M3_CORE ** 2) * ln) * 7.85e-3
    return g


def mass_table():
    """[(name, quantity, grams each, grams total)] for the printed parts on the car."""
    return [(n, QTY[n], g := printed_mass(n), g * QTY[n]) for n in PRINTED if n not in FIXTURES]

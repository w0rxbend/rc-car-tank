"""The assembly order as executable data. tests/test_assembly.py walks through it and checks every path and key reach.

A Step adds parts (or finished sub-units) to a unit. `path` lists the poses a part passes through, from its seat
outwards; `screws` follow the part and each must have a clear entry path and 60 mm hex-key path at that moment.
Front axle steps are in the front axle frame at full droop, rear axle steps in the rear frame at full rear droop,
and body steps in the car frame.
"""
from dataclasses import dataclass
import math

import cadquery as cq

from . import car, chassis, params as p, rear_drive as rd, suspension as sus

DROOP = -p.TRAVEL_DROOP
REAR_DROOP = -p.REAR_TRAVEL_DROOP
REACH = (.5, 2, 5, 10, 18, 30, 50, 75)          # mm along a straight path
SERVICE_RACK = 5.0                              # rack position that brings the inner tie-rod screw under the arm slot
KEY_D, KEY_L = 2.5, 60.0                        # straight end of a 2.0 mm hex key, with some play
SHOCK_PATH = (
    (0, 0, -2), (-1, 0, -2), (-2, 0, -4), (-2, 0, -7), (-3, 0, -10), (-3.5, 1, -11), (-4, 2, -12),
    (-4, 5, -12), (-5, 8, -12), (-5.5, 13, -12), (-6, 20, -12), (-6, 28, -12), (-6, 36, -14),
    (-6, 50, -14), (-6, 90, -14),
)   # (y, z, deg) for front shock installation through upper arm window
COVER_SERVICE_PATH = (
    (0.5, 0.0), (2.0, 0.0), (5.0, 0.0), (8.5, 0.0),
    (8.5, 5.0), (8.5, 15.0), (8.5, 30.0), (8.5, 55.0), (8.5, 85.0),
)   # (dy, dz) in car/rear frame: slide +8.5 mm in +Y, then lift straight out (+Z) between rear_module spars


@dataclass
class Step:
    title: str
    parts: tuple = ()           # part names, or names of finished units
    path: object = None         # None: first part of a unit; str: why no path is checked; else a list of transforms
    screws: tuple = ()
    unit: str = "axle"
    snap: tuple = ()            # (partner, distance): printed snaps bend within this distance of the seat


def along(x, y, z, reach=REACH):
    return [lambda s, k=k: s.translate((k * x, k * y, k * z)) for k in reach]


UP, DOWN = along(0, 0, 1), along(0, 0, -1)


def _waypoints(pts):
    return [lambda s, q=q: s.translate(q) for q in pts]


def _shock_path(side):
    y, z = sus.solve_pose(DROOP)["shock_eye"]

    def move(s, dy, dz, deg):
        return sus.rot_x(s, side * deg, side * y, z).translate((0, side * dy, dz))

    return [lambda s, q=q: move(s, *q) for q in SHOCK_PATH]


def _wheel_axis(side):
    """Outboard direction of the front wheel axis in the front axle frame at full droop."""
    pose = sus.solve_pose(DROOP)
    a, b = (
        sus.place_corner(cq.Workplane("XY").box(1, 1, 1).translate((0, y, 0)), pose, side).val().Center()
        for y in (0, 1)
    )
    return (b - a).toTuple()


def _motor_slide_axis():
    """Unit direction along +u (out of the motor pocket) in the rear frame at REAR_DROOP."""
    arm_deg = rd.solve_rear_pose(REAR_DROOP)["arm_deg"]
    th = math.radians(p.MOTOR_TILT_DEG + arm_deg)
    return (math.cos(th), 0.0, math.sin(th))


def _clip_slide_axis():
    """Unit direction along trailing-arm local -X (rear_axle_clip exit) in the rear frame at REAR_DROOP."""
    arm_deg = rd.solve_rear_pose(REAR_DROOP)["arm_deg"]
    th = math.radians(arm_deg)
    return (-math.cos(th), 0.0, -math.sin(th))


def _arm(which, side):
    return f"{which}_arm" + ("_mirrored" if side == "right" else "")


# --- Front axle -------------------------------------------------------------------

def front_axle_items():
    """name -> solid of the complete front axle at full droop (front axle frame)."""
    out = {n: s for n, _, s in sus.front_axle(DROOP)}
    out |= {n: chassis.PRINTED[n]() for n in chassis.axle_parts("front")}
    return out | dict(car.front_screws(DROOP))


def front_axle_steps():
    """Executable build order for the front free-wheel double-wishbone steering axle."""
    steps, sides = [], (("left", 1), ("right", -1))
    for t, side in sides:
        out = along(*_wheel_axis(side))
        inboard = along(*(-v for v in _wheel_axis(side)))
        c, w, k = f"{t} corner", f"{t} wheel", f"{t} shock"
        steps += [
            Step("Front corner", (f"{t}/front_upright",), unit=c),
            Step("Front corner", (f"{t}/c_hub",), inboard,
                 (f"{t}/screw_M3x12_kingpin0", f"{t}/screw_M3x12_kingpin1"), c),
            Step("Front wheel", (f"{t}/front_rim",), unit=w),
            Step("Front wheel", (f"{t}/tire",), "TPU stretches over the rim", unit=w),
            Step("Front wheel", (f"{t}/rim_ring",), out, unit=w, snap=(f"{t}/tire", 10)),
            Step("Front wheel", (f"{t}/bearing_6804",), out, unit=w),
            Step("Front shock", (f"{t}/shock_rod", f"{t}/shock_spring", f"{t}/shock_tube"), unit=k),
        ]
    steps += [
        Step("Steering rack", ("rack",), unit="steering"),
        Step("Steering rack", ("saver_spring",), UP, unit="steering"),
        Step("Steering rack", ("peg_carrier",), UP, unit="steering"),
        Step("Steering servo", ("servo",), unit="servo unit"),
        Step("Steering servo", ("horn_adapter",), DOWN, unit="servo unit"),
        Step("Front module", ("front_module",)),
        Step("Front module", ("steering",), along(0, 1, 0)),
    ]
    steps += [
        Step("Inner tie-rod screws", (f"{t}/tie_rod",), UP, (f"{t}/screw_M3x12_tie_inner",))
        for t, _ in sides
    ]
    steps += [Step("Front upper arms and deck", (f"{t}/{_arm('upper', t)}",), UP) for t, _ in sides]
    steps += [
        Step("Front upper arms and deck", ("front_shock_deck",), UP,
             tuple(f"screw_M3x12_deck{i}" for i in range(4))),
        Step("Front bumper", ("bumper",), DOWN),
    ]
    steps += [Step("Front lower arms and skid", (f"{t}/{_arm('lower', t)}",), DOWN) for t, _ in sides]
    steps += [
        Step("Front lower arms and skid", ("front_skid_plate",), DOWN,
             ("screw_M3x12_skid0", "screw_M3x12_skid1")),
    ]
    for t, side in sides:
        steps.append(Step(
            "Front shocks", (f"{t} shock",), _shock_path(side),
            (f"{t}/screw_M3x20_shock_upper", f"{t}/screw_M3x20_shock_lower"),
        ))
    for t, side in sides:
        steps.append(Step(
            "Front hubs", (f"{t} corner",), along(0, side, 0),
            tuple(f"{t}/screw_{n}" for n in ("M3x30_lower_pin", "M3x30_upper_pin", "M3x12_tie_outer")),
        ))
    for t, side in sides:
        out = along(*_wheel_axis(side))
        steps += [
            Step("Front wheels", (f"{t} wheel",), out),
            Step("Front wheels", (f"{t}/spindle_cap",), out, (f"{t}/screw_M3x12_spindle",)),
            Step("Front wheels", (f"{t}/front_hub_cap",), out,
                 tuple(f"{t}/screw_M3x12_hub_cap{i}" for i in range(3))),
        ]
    steps += [
        Step("Servo and lid", ("servo unit",), UP),
        Step("Servo and lid", ("servo_lid",), UP, ("screw_M3x12_lid0", "screw_M3x12_lid1")),
    ]
    return steps


# --- Rear live axle ---------------------------------------------------------------

def rear_axle_items():
    """name -> solid of the complete RWD live rear axle at full rear droop (rear frame)."""
    return {n: s for n, _, s in car.rear_axle_assembly(REAR_DROOP, bought=True, gearbox_cover=True)}


def rear_axle_steps():
    """Executable build order for the RWD 2-stage step-up gearbox live rear axle."""
    steps, sides = [], (("left", 1), ("right", -1))
    for t, side in sides:
        out = along(0, side, 0)
        inboard = along(0, -side, 0)
        w, a, h, k = f"{t} rear wheel", f"{t} trailing arm", f"{t} half-shaft", f"{t} rear shock"
        steps += [
            Step("Rear wheel", (f"{t}/rear_rim",), unit=w),
            Step("Rear wheel", (f"{t}/tire",), "TPU stretches over the rim", unit=w),
            Step("Rear wheel", (f"{t}/rim_ring",), out, unit=w, snap=(f"{t}/tire", 10)),
            Step("Trailing arm", (f"{t}/rear_trailing_arm_{t}",), unit=a),
            Step("Trailing arm", (f"{t}/rear_bushing",), out, unit=a),
            Step("Half-shaft", (f"{t}/rear_half_shaft_{t}",), unit=h),
            Step("Half-shaft", (f"{t}/rear_axle_sleeve",), inboard, unit=h),
            Step("Rear shock", (f"{t}/shock_rod", f"{t}/shock_spring", f"{t}/shock_tube"), unit=k),
        ]

    # 2-stage step-up gearbox pod sub-assembly
    steps += [
        Step("Rear gearbox", ("rear_gearbox_body",), unit="gearbox"),
        Step("Rear gearbox", ("n20_motor",), along(*_motor_slide_axis()), unit="gearbox"),
        Step("Rear gearbox", ("gear_stage1_drive",), along(0, 1, 0), unit="gearbox"),
        Step("Rear gearbox", ("compound_laygear",), along(0, 1, 0), unit="gearbox"),
        Step("Rear gearbox", ("gear_stage2_output",), along(0, 1, 0), unit="gearbox"),
        Step("Rear gearbox", ("rear_gearbox_cover",), along(0, 1, 0),
             ("screw_M3x30_layshaft", "screw_M3x12_cover0", "screw_M3x12_cover1",
              "screw_M3x12_cover2", "screw_M3x12_cover3"),
             unit="gearbox"),
    ]

    # Rear chassis module & live-axle integration
    left_arm_path = _waypoints([
        (0, 0, 2), (0, 0, 6), (0, 0, 10), (0, 0, 14),
        (0, 8, 14), (0, 18, 14), (0, 32, 14), (0, 55, 14), (0, 85, 14),
    ])
    right_arm_path = _waypoints([
        (0, 0, 2), (0, 0, 6), (0, 0, 10), (0, 0, 14),
        (0, -8, 14), (0, -18, 14), (0, -32, 14), (0, -55, 14), (0, -85, 14),
    ])
    # Gearbox drops straight down into rear_module shifted -2 mm in Y, then slides +2 mm into left flange spool bore.
    gearbox_path = _waypoints([
        (0, -0.5, 0), (0, -2.0, 0), (0, -2.0, 5), (0, -2.0, 12),
        (0, -2.0, 24), (0, -2.0, 42), (0, -2.0, 70),
    ])

    steps += [
        Step("Rear module", ("rear_module",)),
        Step("Rear bumper and clip", ("bumper",), DOWN),
        Step("Rear bumper and clip", ("rear_bumper_clip",), DOWN,
             ("screw_M3x12_clip0", "screw_M3x12_clip1")),
        Step("Rear skid plate", ("rear_skid_plate",), DOWN,
             ("screw_M3x12_skid0", "screw_M3x12_skid1")),
        Step("Mount live axle", ("left trailing arm",), left_arm_path, ("left/screw_M3x20_pivot",)),
        Step("Mount live axle", ("gearbox",), gearbox_path,
             ("left/screw_M3x20_flange0", "left/screw_M3x20_flange1")),
        Step("Mount live axle", ("right trailing arm",), right_arm_path,
             ("right/screw_M3x20_pivot", "right/screw_M3x20_flange0", "right/screw_M3x20_flange1")),
        Step("Install half-shafts", ("left half-shaft",), along(0, 1, 0)),
        Step("Install half-shafts", ("left/rear_axle_clip",), along(*_clip_slide_axis()),
             snap=("left/rear_half_shaft_left", 6)),
        Step("Install half-shafts", ("right half-shaft",), along(0, -1, 0)),
        Step("Install half-shafts", ("right/rear_axle_clip",), along(*_clip_slide_axis()),
             snap=("right/rear_half_shaft_right", 6)),
        Step("Rear shocks and deck", ("left rear shock",), UP, ("left/screw_M3x20_shock_lower",)),
        Step("Rear shocks and deck", ("right rear shock",), UP, ("right/screw_M3x20_shock_lower",)),
        Step("Rear shocks and deck", ("rear_shock_deck",), UP,
             ("screw_M3x12_deck0", "screw_M3x12_deck1", "screw_M3x12_deck2", "screw_M3x12_deck3",
              "left/screw_M3x20_shock_upper", "right/screw_M3x20_shock_upper")),
    ]
    for t, side in sides:
        out = along(0, side, 0)
        steps += [
            Step("Rear wheels", (f"{t} rear wheel",), out),
            Step("Rear wheels", (f"{t}/rear_hub_washer",), out, (f"{t}/screw_M3x20_wheel",)),
        ]
    return steps


# --- Body -------------------------------------------------------------------------

BAYS = {
    "power bay": ("power_sled", "bms", "fuse", "buck_3v", "buck_5v", "capacitor"),
    "signal bay": ("signal_sled", "driver_1", "esp32"),
}


def body_items():
    return {n: s for n, _, s in car.build(DROOP, 0.0, REAR_DROOP, detail=False)}


def body_steps():
    axles = tuple(
        n for n in body_items()
        if n.split("/")[0] in ("front", "rear") and not n.endswith("screw_M3x12_lock")
    )
    steps = [Step("Bays", v, unit=k) for k, v in BAYS.items()]
    steps += [
        Step("Tub", axles),
        Step("Tub", ("tub",), UP, ("front/screw_M3x12_lock", "rear/screw_M3x12_lock")),
    ]
    steps += [Step("Sleds", (k,), UP, snap=("tub", 6)) for k in BAYS]
    return steps + [
        Step("Sleds", ("switch",), along(0, 1, 0, (.5, 2, 5, 10, 18, 30))),
        Step("Battery", ("battery",), UP),
        Step("Battery", ("battery_wires_front", "battery_wires_rear"), "flexible wires"),
        Step("Battery", ("battery_strap",), "TPU strap stretches over its hooks"),
        Step("Shell", ("shell",), "fingers bend; see test_shell_comes_off"),
    ]


# --- Screws -------------------------------------------------------------------------

def screw_axis(name, solid):
    """(unit vector from tip to head, centre of the head's top face)."""
    flat = max(solid.faces("%PLANE").vals(), key=lambda f: f.Area() if f.normalAt().Length else 0)
    ends = [f for f in solid.faces("%PLANE").vals() if abs(f.Area() - flat.Area()) > .3]
    tip = min(ends, key=lambda f: f.Area()).Center()
    heads = [f for f in solid.faces("%PLANE").vals() if f.Area() > flat.Area() - .3]
    top = max(heads, key=lambda f: (f.Center() - tip).Length).Center()
    return (top - tip).normalized(), top


def screw_tools(name, solid):
    """(space the screw needs on its way in, space for the 2.0 mm hex key)."""
    d, top = screw_axis(name, solid)
    length = float(name.split("x")[1].split("_")[0])
    head_d, head_h = p.M3_HEAD_D, p.M3_HEAD_H
    seat = top - d * (head_h - .02)
    entry = cq.Solid.makeCylinder(head_d / 2, length + head_h + 1, seat, d)
    key = cq.Solid.makeCylinder(KEY_D / 2, KEY_L, top + d * .02, d)
    return cq.Workplane(obj=entry), cq.Workplane(obj=key)

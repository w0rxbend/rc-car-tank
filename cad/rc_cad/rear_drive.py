"""RWD live rear axle, 2-stage step-up gearbox pod, trailing arms, half-shafts, bushings & rear rims.

Rear frame: X forward (toward tub), Y left, Z up; origin = rear axle static centre (x_car = -135.0).
Rear wheel parts (`rear_rim`, `rear_hub_washer`) are built in the corner frame (origin = wheel centre,
+Y outboard) matching `front_corner.py`, then placed onto the live axle at |Y| = TRACK / 2.
"""
import math

import cadquery as cq
from . import gears, params as p
from .gears import block, cyl, d_shaft, hex_prism, on_bed, rot_y_ccw, vcyl, _y_down, _y_up

HALF_TRACK = p.TRACK / 2.0

# --- Private constants ----------------------------------------------------------

# Motor & pod envelope
MOTOR_Y0 = p.MOTOR_BODY_Y[1] - p.MOTOR_1218_H      # -13.80 mm (0.30 mm clear of POD_WALL_R[1] = -14.10)
MOTOR_Y1 = p.MOTOR_BODY_Y[1]                       # -3.80 mm (seats flush against POD_BULKHEAD_Y[0])
MOTOR_U_GB = (-p.MOTOR_1218_SHAFT_INSET, p.MOTOR_1218_GB_L - p.MOTOR_1218_SHAFT_INSET)   # (-4.5, +13.5)
MOTOR_U_CAN = (MOTOR_U_GB[1], MOTOR_U_GB[1] + p.MOTOR_1218_CAN_L)                        # (+13.5, +28.5)
MOTOR_U_WIRE = (MOTOR_U_CAN[1], MOTOR_U_CAN[1] + p.MOTOR_1218_WIRE_L)                    # (+28.5, +31.5)
MOTOR_BOSS_BORE_D = p.MOTOR_1218_BOSS_D + 0.40     # 5.40 mm locating bore / U-slot in bulkhead

# Largest gear tip radii across all presets (34T drive r_a=17.80, 18T driven r_a=10.00)
MAX_DRIVE_RA = max(gears.tip_radius(zd, xd) for zd, _, xd, _ in p.GEAR_PRESETS.values())
MAX_DRIVEN_RA = max(gears.tip_radius(zn, xn) for _, zn, _, xn in p.GEAR_PRESETS.values())
CAV_R_BIG = MAX_DRIVE_RA + p.GEAR_RADIAL_CLEAR      # 18.80 mm
CAV_R_SMALL = MAX_DRIVEN_RA + p.GEAR_RADIAL_CLEAR   # 11.00 mm
POD_R_BIG = CAV_R_BIG + p.GEAR_CASE_WALL            # 20.80 mm
POD_R_SMALL = CAV_R_SMALL + p.GEAR_CASE_WALL        # 13.00 mm

# Fastener coordinates in rear-frame XZ
FLANGE_BOLTS = ((-7.5, 12.0), (10.7, -9.2))         # 2x M3x20/side; zmin = -13.0 >= -13.1, clear of cradle/gusset
COVER_SCREWS = ((-14.5, 17.5), (10.0, 53.4), (38.5, 9.0), (33.5, 0.2))   # 4x M3x12; all clear at static & full droop
FLANGE_THICK = 5.0                                  # trailing-arm flange Y = 16.5..21.5
FLANGE_SEAT_Y = p.POD_FLANGE_Y + FLANGE_THICK       # 21.5 mm
BOSS_R = 3.5                                        # M3 screw boss outer radius

# Cover internal retention features
STAGE1_STOP_OD = 9.0                                # traps gear_stage1_drive hub (Y <= 6.20) at Y = 6.45
MOTOR_STOP_U = (MOTOR_U_CAN[1] + 0.25, MOTOR_U_CAN[1] + 2.75)   # +28.75..+31.25 behind motor can
MOTOR_STOP_V = (4.65, 7.15)                         # clears central wire terminals (|v| <= 4.5)
MOTOR_STOP_Y0 = -13.0                               # extends across motor pocket height

# Trailing arm & lower shock clevis
PIVOT_EYE_OD = 10.0
SHOCK_LUG_OUT_T = p.SHOCK_LUG_T                     # 5.5 mm near (outboard) lug -> Y = 53.2..58.7
SHOCK_LUG_IN_T = 9.1                                # blind far (inboard) lug -> Y = 37.7..46.8 (> 35.5 bridge)
SHOCK_SEAT_Y = p.REAR_ARM_Y + p.SHOCK_LUG_GAP / 2.0 + SHOCK_LUG_OUT_T   # 58.7 mm
SPOOL_BORE_D = p.REAR_SPOOL_OD + 0.40               # 12.40 mm radial journal in body & cover
FLANGE_SPOOL_CLEAR_D = p.REAR_SPOOL_OD + 0.60       # 12.60 mm clearance bore inside left/right arm flange
BUSH_PRESS_ID = p.REAR_BUSH_OD + 0.10               # 18.10 mm press-fit bore in trailing-arm boss

# Half-shaft split & wheel screw engagement
SPLIT_GAP = 0.05                                    # per side -> 0.10 mm gap between L & R half-shafts
AXLE_PILOT_Y_IN = 92.5                              # blind M3_PILOT depth from |Y|=108.35 (15.85 mm deep)

# Rear rim (corner frame; barrel, groove & ring legs match front_corner / RC-car verbatim)
RIM_RELIEF_Y = (-16.5, 10.0)
GROOVE_HALF, GROOVE_T = 4.0, 1.0
WEB_T = 4.2
LEG_R, LEG_W, LEG_Y0 = (35.0, 37.0), 6.0, 11.0
LEG_BARB = 0.6
TIRE_PITCH = 360.0 / p.TIRE_LUGS
LEG_DEG = tuple(TIRE_PITCH * (2 * i + 0.5) for i in range(p.RING_LEGS))
HEX_POCKET_Y1 = p.REAR_HUB_Y[1] - HALF_TRACK + 0.20     # +3.55 mm in corner frame (0.20 mm axial clear)
WASHER_RECESS_D = p.REAR_HUB_WASHER_OD + 0.40           # 12.40 mm
WASHER_Y0 = p.REAR_RIM_HUB_Y[1] - p.REAR_HUB_WASHER_T   # +6.50 mm in corner frame
WASHER_Y1 = p.REAR_RIM_HUB_Y[1]                         # +8.50 mm in corner frame (flush with hub face)

M3_CORE = 2.5


# --- Small local helpers --------------------------------------------------------

def _spin(points):
    """Revolve an (r, y) polygon around the wheel axis (corner frame)."""
    return cq.Workplane("XY").polyline(points).close().revolve(360, (0, 0, 0), (0, 1, 0))


def _turn(shape, deg):
    """Rotate around the Y axis."""
    return shape.rotate((0.0, 0.0, 0.0), (0.0, 1.0, 0.0), deg)


def _hull_circles(circles, y0, y1):
    """Smooth convex hull around a list of (cx, cz, r) circles extruded along Y from y0 to y1."""
    solids = [cyl(2.0 * r, y0, y1, x=cx, z=cz) for cx, cz, r in circles]
    out = solids[0]
    for s in solids[1:]:
        out = out.union(s)
    # Pairwise tangent bars join adjacent circles cleanly into one smooth housing.
    for i in range(len(circles)):
        x1, z1, r1 = circles[i]
        x2, z2, r2 = circles[(i + 1) % len(circles)]
        d = math.hypot(x2 - x1, z2 - z1)
        if d <= abs(r1 - r2) + 1e-6:
            continue
        ang = math.atan2(z2 - z1, x2 - x1)
        gamma = math.acos(max(-1.0, min(1.0, (r1 - r2) / d)))
        pts = []
        for sgn in (1.0, -1.0):
            a = ang + sgn * gamma
            pts.append((x1 + r1 * math.cos(a), z1 + r1 * math.sin(a)))
        for sgn in (-1.0, 1.0):
            a = ang + sgn * gamma
            pts.append((x2 + r2 * math.cos(a), z2 + r2 * math.sin(a)))
        bar = cq.Workplane("XZ", origin=(0.0, y0, 0.0)).polyline(pts).close().extrude(-(y1 - y0))
        out = out.union(bar)
    return out


def _motor_to_rear(shape):
    """Transform a solid from motor-local (u=X, v=Z, origin=motor shaft) into rear frame."""
    mx, mz = p.MOTOR_SHAFT_XZ
    return rot_y_ccw(shape, p.MOTOR_TILT_DEG).translate((mx, 0.0, mz))


def _screw(length, axis, seat, at, core=M3_CORE, head=(p.M3_HEAD_D, p.M3_HEAD_H)):
    """Fastener solid matching RC-car/car.py convention."""
    sign, ax = (-1 if axis[0] == "-" else 1), axis[-1]
    tip, top = sorted((seat, seat + sign * length)), sorted((seat, seat - sign * head[1]))
    if ax == "y":
        return cyl(core, *tip, x=at[0], z=at[1]).union(cyl(head[0], *top, x=at[0], z=at[1]))
    raise ValueError(f"Unsupported screw axis: {axis!r}")


# --- Rear trailing-arm kinematics (self-contained) ------------------------------

def solve_rear_pose(bump=0.0):
    """Rigid rear live-axle trailing arm hinged at REAR_PIVOT_XZ = (48.0, -4.0).

    Returns arm_deg (CCW in XZ; negative = bump upward), axle_xz, shock_lower (XZ), shock_len.
    """
    px, pz = p.REAR_PIVOT_XZ
    ox0, oz0 = -px, -pz
    r = math.hypot(ox0, oz0)
    a0 = math.atan2(oz0, ox0)
    val = (bump - pz) / r
    if abs(val) > 1.0:
        raise ValueError(f"Rear bump={bump} exceeds trailing arm reach")
    a_new = math.pi - math.asin(val)
    th = a_new - a0

    def xform(x, z):
        dx, dz = x - px, z - pz
        c, s = math.cos(th), math.sin(th)
        return px + dx * c - dz * s, pz + dx * s + dz * c

    sl = xform(p.REAR_SHOCK_LOWER[0], p.REAR_SHOCK_LOWER[2])
    su = (p.REAR_SHOCK_UPPER[0], p.REAR_SHOCK_UPPER[2])
    return {
        "arm_deg": math.degrees(th),
        "axle_xz": xform(0.0, 0.0),
        "shock_lower": sl,
        "shock_len": math.dist(sl, su),
    }


def place_on_rear_axle(shape, bump=0.0):
    """Rotate a live-axle solid from static ride to the given rear bump height."""
    if abs(bump) < 1e-9:
        return shape
    deg = solve_rear_pose(bump)["arm_deg"]
    px, pz = p.REAR_PIVOT_XZ
    return rot_y_ccw(shape, deg, cx=px, cz=pz)


# --- Bought part: 1218 right-angle brass-gearbox N20 3V 30 RPM motor ------------

def n20_motor(shaft_deg=0.0):
    """Bought 1218 right-angle N20 gearmotor envelope in the rear frame."""
    y0, y1 = MOTOR_Y0, MOTOR_Y1
    w = p.MOTOR_1218_W
    gb = block(MOTOR_U_GB, (y0, y1), (-w / 2.0, w / 2.0))
    # N20 motor can: 12 mm OD cylinder with 10 mm parallel flats along Y.
    can_cyl = (cq.Workplane("YZ", origin=(MOTOR_U_CAN[0], (y0 + y1) / 2.0, 0.0))
               .circle(w / 2.0).extrude(p.MOTOR_1218_CAN_L))
    can = can_cyl.intersect(block(MOTOR_U_CAN, (y0, y1), (-w / 2.0, w / 2.0)))
    # Endbell & solder terminal allowance behind motor can.
    wire = block(MOTOR_U_WIRE, (y0 + 1.2, y1 - 1.2), (-4.5, 4.5))
    # Brass locating boss & perpendicular 3 mm D-shaft along +Y.
    boss = cyl(p.MOTOR_1218_BOSS_D, y1 - 0.2, y1 + p.MOTOR_1218_BOSS_L)
    body = _motor_to_rear(gb.union(can).union(wire).union(boss))
    mx, mz = p.MOTOR_SHAFT_XZ
    shaft = rot_y_ccw(d_shaft(y1 - 0.2, y1 + p.SHAFT_L), shaft_deg).translate((mx, 0.0, mz))
    return body.union(shaft)


# --- Gearbox pod: body & removable cover ----------------------------------------

def _flange_outline(y0, y1, grow=0.0):
    """Shared footprint of the trailing-arm mounting flange around O and FLANGE_BOLTS."""
    return _hull_circles(
        ((0.0, 0.0, p.REAR_AXLE_TUBE_OD / 2.0 + 1.5 + grow),
         (FLANGE_BOLTS[0][0], FLANGE_BOLTS[0][1], BOSS_R + 0.3 + grow),
         (FLANGE_BOLTS[1][0], FLANGE_BOLTS[1][1], BOSS_R + 0.3 + grow)),
        y0, y1,
    )


def _pod_outline(y0, y1):
    """Shared outer profile of gearbox body in the rear frame."""
    ox, oz = p.AXLE_SHAFT_XZ
    lx, lz = p.LAYSHAFT_XZ
    mx, mz = p.MOTOR_SHAFT_XZ
    main = _hull_circles(((ox, oz, POD_R_SMALL), (lx, lz, POD_R_BIG), (mx, mz, POD_R_BIG)), y0, y1)
    # Flange bolt ears & cover perimeter screw ears merged cleanly into the hull.
    for cx, cz in FLANGE_BOLTS + COVER_SCREWS:
        main = main.union(cyl(2.0 * BOSS_R, y0, y1, x=cx, z=cz))
    return main


def _motor_cradle_outer(y0, y1):
    """Reinforced outer wall wrapping the 1218 motor pocket (leaves +u wire mouth open)."""
    u0 = MOTOR_U_GB[0] - 0.15 - p.GEAR_CASE_WALL
    u1 = MOTOR_U_CAN[1] + 0.20
    half_v = p.MOTOR_1218_W / 2.0 + p.MOTOR_CLEAR / 2.0 + p.GEAR_CASE_WALL
    return _motor_to_rear(block((u0, u1), (y0, y1), (-half_v, half_v)))


def rear_gearbox_body():
    """Main structural live-axle gearbox pod (Y = -16.30..+13.95, flange bosses to +16.35). Prints right face (-Y) down."""
    y_min, y_max = p.POD_WALL_R[0], p.STAGE2_CAVITY_Y[1]
    y_cov = p.POD_COVER_Y[1]
    ox, oz = p.AXLE_SHAFT_XZ
    lx, lz = p.LAYSHAFT_XZ
    mx, mz = p.MOTOR_SHAFT_XZ

    body = _pod_outline(y_min, y_max)
    # Extend the trailing-arm flange bosses directly to Y = +16.35 so the left trailing arm bolts straight
    # to rear_gearbox_body, leaving rear_gearbox_cover independently removable without removing wheels or arms.
    body = body.union(_flange_outline(y_max - 0.5, y_cov))
    # Motor pocket outer cradle spans from right outer wall through bulkhead (Y = -16.30..-1.80).
    body = body.union(_motor_cradle_outer(y_min, p.POD_BULKHEAD_Y[1]))

    # 1. Motor pocket (Y = -14.10..-3.80), open forward along +u for slide-in assembly & wire exit.
    c = p.MOTOR_CLEAR / 2.0
    pocket_u = (MOTOR_U_GB[0] - c, MOTOR_U_WIRE[1] + 10.0)
    pocket_v = (-p.MOTOR_1218_W / 2.0 - c, p.MOTOR_1218_W / 2.0 + c)
    body = body.cut(_motor_to_rear(block(pocket_u, p.MOTOR_BODY_Y, pocket_v)))

    # 2. Bulkhead locating seat & full-depth D-shaft entry U-slot (Y = -3.80..+13.95)
    #    so the 5.0 mm brass boss & 10.0 mm D-shaft slide straight in along -u with zero overhang on the bed.
    r_b = MOTOR_BOSS_BORE_D / 2.0
    bh_y = (p.POD_BULKHEAD_Y[0] - 0.2, y_cov + 1.0)
    bh_slot = cyl(MOTOR_BOSS_BORE_D, *bh_y).union(block((0.0, pocket_u[1]), bh_y, (-r_b, r_b)))
    body = body.cut(_motor_to_rear(bh_slot))

    # 3. Gear cavities (open all the way through y_cov + 1.0 so all 3 gears drop straight in from +Y):
    body = body.cut(cyl(2.0 * CAV_R_BIG, p.STAGE1_CAVITY_Y[0], y_cov + 1.0, x=mx, z=mz))
    body = body.cut(cyl(2.0 * CAV_R_SMALL, p.STAGE1_CAVITY_Y[0], y_cov + 1.0, x=lx, z=lz))
    body = body.cut(cyl(2.0 * CAV_R_BIG, p.STAGE2_CAVITY_Y[0], y_cov + 1.0, x=lx, z=lz))
    body = body.cut(cyl(2.0 * CAV_R_SMALL, p.STAGE2_CAVITY_Y[0], y_cov + 1.0, x=ox, z=oz))

    # 4. Clearance notch for the cover's integral motor-stop finger (prevents body/cover overlap).
    ms_cut = _motor_to_rear(block((MOTOR_STOP_U[0] - 0.25, MOTOR_STOP_U[1] + 0.25),
                                  (MOTOR_STOP_Y0 - 0.3, y_cov + 1.0),
                                  (MOTOR_STOP_V[0] - 0.25, MOTOR_STOP_V[1] + 0.25)))
    body = body.cut(ms_cut)

    # 5. Output spool inboard radial journal (Y = +5.50..+6.45) and right half-shaft clearance bore.
    body = body.cut(cyl(SPOOL_BORE_D, p.REAR_SPOOL_Y[0] - 0.20, p.STAGE2_CAVITY_Y[0] + 0.5, x=ox, z=oz))
    body = body.cut(cyl(p.REAR_AXLE_TUBE_ID, y_min - 1.0, p.STAGE2_CAVITY_Y[0] + 0.5, x=ox, z=oz))

    # 6. Layshaft M3x30 blind pilot bore (threads into 14.5 mm solid boss from Y = -1.80 to -14.20).
    body = body.cut(cyl(p.M3_PILOT, -14.20, p.STAGE1_CAVITY_Y[0] + 1.0, x=lx, z=lz))

    # 7. 4x M3x12 cover screw pilot bores (Y = +13.95 down to +3.50 -> 9.6 mm thread engagement).
    for cx, cz in COVER_SCREWS:
        body = body.cut(cyl(p.M3_PILOT, 3.50, y_cov + 1.0, x=cx, z=cz))

    # 8. 2x M3x20 trailing-arm flange bolt through-pilot bores (left stops at +1.5, right at -1.5).
    for cx, cz in FLANGE_BOLTS:
        body = body.cut(cyl(p.M3_PILOT, y_min - 1.0, y_cov + 1.0, x=cx, z=cz))

    return body


def rear_gearbox_cover():
    """Removable left gear service lid (Y = 13.95..16.35). Prints outer (+Y) face down.

    Clears the left trailing-arm flange so the cover slides +8.5 mm in +Y and lifts straight out (+Z)
    for gear-ratio swaps without removing the rear wheels, trailing arms, or tub.
    """
    y0, y1 = p.POD_COVER_Y
    lx, lz = p.LAYSHAFT_XZ
    mx, mz = p.MOTOR_SHAFT_XZ

    cover = _hull_circles(((lx, lz, POD_R_BIG), (mx, mz, POD_R_BIG)), y0, y1)
    for cx, cz in COVER_SCREWS:
        cover = cover.union(cyl(2.0 * BOSS_R, y0, y1, x=cx, z=cz))
    # Integral axial-stop boss at M traps gear_stage1_drive (hub ends at Y=+6.20) with 0.25 mm play.
    cover = cover.union(cyl(STAGE1_STOP_OD, p.STAGE2_CAVITY_Y[0], y0 + 0.5, x=mx, z=mz))
    # Integral motor-stop finger locks the N20 motor can axially once cover is bolted on.
    # Tie finger base back into the cover plate with a small bridge tab at Y = 13.95..16.35.
    finger = _motor_to_rear(block(MOTOR_STOP_U, (MOTOR_STOP_Y0, y1), MOTOR_STOP_V))
    bridge = _motor_to_rear(block((MOTOR_STOP_U[0] - 8.0, MOTOR_STOP_U[1]), (y0, y1), MOTOR_STOP_V))
    cover = cover.union(finger).union(bridge)

    # Clear the left trailing-arm flange & extended body flange bosses so cover removes independently.
    cover = cover.cut(_flange_outline(y0 - 1.0, y1 + 1.0, grow=0.25))
    # Layshaft M3x30 pass-through bore & 4x M3x12 cover screws.
    cover = cover.cut(cyl(p.M3_CLEAR, y0 - 1.0, y1 + 1.0, x=lx, z=lz))
    for cx, cz in COVER_SCREWS:
        cover = cover.cut(cyl(p.M3_CLEAR, y0 - 1.0, y1 + 1.0, x=cx, z=cz))
    return cover


# --- Live-axle trailing arms (L & R, mirrored across XZ) ------------------------

def rear_trailing_arm_left():
    """Left (+Y) live-axle tube, keyed pod flange, bushing boss, trailing beam & shock clevis."""
    y_fl = p.POD_FLANGE_Y                       # 16.5 mm
    y_fl1 = FLANGE_SEAT_Y                       # 21.5 mm
    by0, by1 = p.REAR_BUSH_HOUSING_Y            # (88.0, 99.0)
    b0, b1 = p.REAR_BUSH_Y                      # (89.0, 99.0)
    arm_y = p.REAR_ARM_Y                        # 50.0 mm
    aw = p.REAR_ARM_W / 2.0                     # 4.0 mm
    px, pz = p.REAR_PIVOT_XZ                    # (48.0, -4.0)
    sx, _, sz = p.REAR_SHOCK_LOWER              # (17.5, 50.0, 1.0)

    # 1. Pod mounting flange (Y = 16.5..21.5) spanning axle tube & two flange bolt bosses.
    flange = _hull_circles(
        ((0.0, 0.0, p.REAR_AXLE_TUBE_OD / 2.0 + 1.5),
         (FLANGE_BOLTS[0][0], FLANGE_BOLTS[0][1], BOSS_R + 0.3),
         (FLANGE_BOLTS[1][0], FLANGE_BOLTS[1][1], BOSS_R + 0.3)),
        y_fl, y_fl1,
    )

    # 2. Live-axle tube (Y = 16.5..88.5) + outboard bushing housing boss (Y = 88.0..99.0).
    tube = cyl(p.REAR_AXLE_TUBE_OD, y_fl, by0 + 0.5)
    bush_boss = cyl(p.REAR_BUSH_HOUSING_OD, by0, by1)

    # 3. Trailing-arm beam at Y = 50.0 (width 8.0 mm) from axle tube to pivot eye (48.0, -4.0).
    #    Keep underside above Z = -7.0 under X = 11.5 so the lower flange bolt has straight hex-key access,
    #    and keep top edge at Z <= -2.5 under X = 12..34 so the tilted rear shock perch & spring clear at full droop.
    beam_pts = [
        (-4.0, -6.5), (4.0, -6.5), (px, pz - 4.5), (px, pz + 4.5),
        (41.5, -1.5), (34.0, -2.5), (12.0, -2.5), (7.0, 4.0), (-4.0, 6.5),
    ]
    beam = (cq.Workplane("XZ", origin=(0.0, arm_y - aw, 0.0))
            .polyline(beam_pts).close().extrude(-2.0 * aw))
    pivot_eye = cyl(PIVOT_EYE_OD, arm_y - aw, arm_y + aw, x=px, z=pz)

    # Side gussets tying trailing beam into axle tube (kept clear of flange bolts & bridge spars).
    gusset = (cq.Workplane("XY", origin=(0.0, 0.0, -6.0))
              .polyline([(2.0, arm_y - 10.5), (14.0, arm_y - aw), (14.0, arm_y + aw),
                         (2.0, arm_y + 10.5), (-4.0, arm_y + 10.5), (-4.0, arm_y - 10.5)])
              .close().extrude(11.0))

    # 4. Integrated lower shock clevis at (17.5, 50.0, 1.0), eyes strictly parallel to Y.
    gap_half = p.SHOCK_LUG_GAP / 2.0            # 3.2 mm
    eye_r = p.SHOCK_EYE_D / 2.0                 # 4.75 mm
    lug_out = (arm_y + gap_half, arm_y + gap_half + SHOCK_LUG_OUT_T)    # (53.2, 58.7)
    lug_in = (arm_y - gap_half - SHOCK_LUG_IN_T, arm_y - gap_half)      # (37.7, 46.8)
    lugs = None
    for ly0, ly1 in (lug_in, lug_out):
        lug_base = (cq.Workplane("XZ", origin=(0.0, ly0, 0.0))
                    .polyline([(sx - eye_r - 2.5, -5.5), (sx - eye_r, sz),
                               (sx + eye_r, sz), (sx + eye_r + 2.5, -5.5)])
                    .close().extrude(-(ly1 - ly0)))
        lug_top = cyl(p.SHOCK_EYE_D, ly0, ly1, x=sx, z=sz)
        part = lug_base.union(lug_top)
        lugs = part if lugs is None else lugs.union(part)

    # Structural cradle floor directly under the shock clevis lugs (keeps Z <= -4.6 inside slot, >= -6.1 above flange1).
    cradle = block((sx - eye_r - 2.5, sx + eye_r + 2.5), (lug_in[0], lug_out[1]), (-6.1, -4.6))

    body = flange.union(tube).union(bush_boss).union(beam).union(pivot_eye).union(gusset).union(lugs).union(cradle)

    # --- Cuts ---
    # Shock eye clearance slot (R = 5.6 mm around (17.5, 1.0) open upward inside Y = 46.8..53.2).
    slot_y = (arm_y - gap_half, arm_y + gap_half)
    shock_clear = (cyl(11.2, *slot_y, x=sx, z=sz)
                   .union(block((sx - 5.6, sx + 5.6), slot_y, (sz, sz + 12.0))))
    body = body.cut(shock_clear)

    # Shock clevis M3x20 holes: outboard clear (53.2..58.7), inboard blind pilot (38.7..46.8).
    body = body.cut(cyl(p.M3_CLEAR, arm_y, lug_out[1] + 1.0, x=sx, z=sz))
    body = body.cut(cyl(p.M3_PILOT, lug_in[0] + 1.0, arm_y, x=sx, z=sz))

    # Pivot M3 through-bore along Y.
    body = body.cut(cyl(p.M3_PIVOT, arm_y - aw - 1.0, arm_y + aw + 1.0, x=px, z=pz))

    # Axle shaft through-bore, spool clearance at flange, and press-fit bushing bore (with 1 mm shoulder at 88..89).
    body = body.cut(cyl(p.REAR_AXLE_TUBE_ID, y_fl - 1.0, by0 + 1.0))
    body = body.cut(cyl(FLANGE_SPOOL_CLEAR_D, y_fl - 1.0, y_fl + 2.0))
    body = body.cut(cyl(13.0, by0 - 0.1, b0 + 0.5))
    body = body.cut(cyl(BUSH_PRESS_ID, b0, by1 + 1.0))

    # Neutral-axis (-X) slot for snap-in rear_axle_clip: leaves top/bottom bending fibers of the axle tube intact.
    body = body.cut(block((-15.0, 5.5), p.REAR_CLIP_SLOT_Y, (-5.5, 5.5)))

    # 2x M3x20 flange clear holes.
    for cx, cz in FLANGE_BOLTS:
        body = body.cut(cyl(p.M3_CLEAR, y_fl - 1.0, y_fl1 + 1.0, x=cx, z=cz))

    return body


def rear_trailing_arm_right():
    """Right (-Y) trailing arm: exact XZ mirror of left trailing arm."""
    return rear_trailing_arm_left().mirror("XZ")


# --- Half-shafts, journal sleeves & greased PETG bushings -----------------------

def _half_shaft(side):
    """Horizontally-printed hex half-shaft (side = +1 left, -1 right) with 5.6 mm clip retention groove."""
    t0, t1 = p.REAR_THRUST_Y        # (99.15, 100.35)
    h0, h1 = p.REAR_HUB_Y           # (100.35, 108.35)
    g0, g1 = p.REAR_CLIP_GROOVE_Y   # (71.7, 74.3)
    if side > 0:
        s_y0, s_y1 = p.REAR_AXLE_SPLIT_Y + SPLIT_GAP, t0
        th_y = (t0, t1)
        hub_y = (h0, h1)
        pilot_y = (AXLE_PILOT_Y_IN, h1 + 1.0)
        gr_y = (g0, g1)
    else:
        s_y0, s_y1 = -t0, p.REAR_AXLE_SPLIT_Y - SPLIT_GAP
        th_y = (-t1, -t0)
        hub_y = (-h1, -h0)
        pilot_y = (-h1 - 1.0, -AXLE_PILOT_Y_IN)
        gr_y = (-g1, -g0)

    shaft = hex_prism(p.REAR_AXLE_HEX_AF, s_y0, s_y1)
    # Recessed 5.6 mm round groove keeps outer envelope <= 7.0 AF so rear_axle_sleeve slides straight over it.
    groove_cut = cyl(12.0, *gr_y).cut(cyl(p.REAR_CLIP_GROOVE_D, gr_y[0] - 0.1, gr_y[1] + 0.1))

    thrust = cyl(p.REAR_THRUST_OD, *th_y)
    hub = hex_prism(p.REAR_HUB_HEX_AF, *hub_y)
    body = shaft.cut(groove_cut).union(thrust).union(hub)
    # Lead-in chamfers on the outer hex tips for easy engagement.
    body = body.faces(">Y" if side > 0 else "<Y").chamfer(0.4)
    body = body.faces("<Y" if side > 0 else ">Y").chamfer(0.4)
    return body.cut(cyl(p.M3_PILOT, *pilot_y))


def rear_axle_clip():
    """Orange PETG snap-in axial retention C-clip (qty=2, |Y|=71.85..74.15).

    Snaps radially from -X through the neutral-axis axle-tube slot onto the half-shaft's 5.6 mm groove,
    positively locking each rear wheel and half-shaft against pulling outward while spinning freely.
    """
    ym = sum(p.REAR_CLIP_GROOVE_Y) / 2.0        # 73.0 mm
    y0, y1 = ym - p.REAR_CLIP_T / 2.0, ym + p.REAR_CLIP_T / 2.0
    # Outer U-body fits snugly inside the +-5.5 mm tube slot (Z = -5.2..+5.2), with a small rear pull tab at -X.
    outer = block((-11.2, 4.9), (y0, y1), (-5.2, 5.2)).edges("|Y").fillet(1.4)
    # Running bore clears 5.6 mm groove by 0.25 mm/side; snap mouth opens toward +X (5.0 mm wide -> 0.3 mm snap/arm).
    bore = cyl(p.REAR_CLIP_GROOVE_D + 0.50, y0 - 1.0, y1 + 1.0)
    mouth = (cq.Workplane("XZ", origin=(0.0, y0 - 1.0, 0.0))
             .polyline([(0.0, -2.5), (2.7, -2.5), (5.3, -4.0), (5.3, 4.0), (2.7, 2.5), (0.0, 2.5)])
             .close().extrude(-(p.REAR_CLIP_T + 2.0)))
    return outer.cut(bore).cut(mouth)


def rear_half_shaft_left():
    """Left (+Y) half-shaft: Y = +11.75..+108.35 (96.60 mm)."""
    return _half_shaft(+1)


def rear_half_shaft_right():
    """Right (-Y) half-shaft: Y = -108.35..+11.65 (120.00 mm)."""
    return _half_shaft(-1)


def rear_axle_sleeve():
    """Vertically-printed round journal sleeve sliding onto the 7.0 AF hex shaft (qty=2, |Y|=89..99)."""
    y0, y1 = p.REAR_BUSH_Y
    c = 0.3
    r = p.REAR_SLEEVE_OD / 2.0
    body = _spin([(0.0, y0), (r - c, y0), (r, y0 + c), (r, y1 - c), (r - c, y1), (0.0, y1)])
    hex_af = p.REAR_AXLE_HEX_AF + 2.0 * p.REAR_SLEEVE_HEX_CLEAR     # 7.20 mm
    return body.cut(hex_prism(hex_af, y0 - 1.0, y1 + 1.0))


def rear_bushing():
    """Greased PETG bushing pressed into trailing-arm boss (qty=2, 12.30 ID x 18.0 OD x 10.0 L)."""
    y0, y1 = p.REAR_BUSH_Y
    c = 0.3
    ro, ri = p.REAR_BUSH_OD / 2.0, p.REAR_BUSH_ID / 2.0
    return _spin([(ri + c, y0), (ro - c, y0), (ro, y0 + c), (ro, y1 - c),
                  (ro - c, y1), (ri + c, y1), (ri, y1 - c), (ri, y0 + c)])


# --- Rear wheel rim & hub washer (corner frame) ---------------------------------

def _ring_leg(grow=0.0):
    (r0, r1), w = LEG_R, LEG_W / 2.0 + grow
    return block((r0 - grow, r1 + grow), (LEG_Y0 - 2.0 * grow, p.WHEEL_W / 2.0 + 0.5), (-w, w))


def rear_rim():
    """Corner frame: 6-spoke 45 deg cone matching front_rim, with 12.30 AF hex drive socket."""
    w = p.WHEEL_W / 2.0
    hr, ri, ro = p.REAR_RIM_HOUSING_OD / 2.0, p.RIM_ID / 2.0, p.RIM_OD / 2.0
    ring = cyl(2.0 * ro, -w, w).cut(cyl(2.0 * ri, -w, w))
    # Tire bead retention groove & even-wall internal relief (identical to front rim).
    g, gt = GROOVE_HALF, GROOVE_T
    ring = ring.cut(cyl(2.0 * ro, -g, g).cut(cyl(2.0 * (ro - gt), -g, g)))
    (y0, y1), r1 = RIM_RELIEF_Y, ro - p.RIM_WALL
    r0, e = r1 - gt, g + p.RIM_WALL
    ring = ring.cut(_spin([(ri - 1, y0), (ri, y0), (r1, y0 + r1 - ri), (r1, -e), (r0, gt - e),
                           (r0, e - gt), (r1, e), (r1, y1 - r1 + ri), (ri, y1), (ri - 1, y1)]))

    # 45 deg spoke cone meeting the central hub cleanly at hub_y1 = +8.5.
    c = w - ri - 0.5
    hy0, hy1 = p.REAR_RIM_HUB_Y
    web = _spin([(hr - 0.5, hy1), (hy1 - c, hy1), (ri + 0.5, w), (ri + 0.5, w - WEB_T),
                 (hr - 0.5, hr - 0.5 + c - WEB_T)])

    n = p.RIM_WINDOWS
    (wr0, wr1), (w0, w1) = p.REAR_WINDOW_R, p.REAR_SPOKE_W
    pts = []
    for r, sw, side in ((wr0, w0, -1), (wr1, w1, -1), (wr1, w1, 1), (wr0, w0, 1)):
        a = math.pi / n - math.asin(sw / 2.0 / r)
        pts.append((r * math.cos(a), side * r * math.sin(a)))
    window = (cq.Workplane("XZ").polyline(pts).close().extrude(40.0, both=True)
              .edges("|Y").fillet(p.REAR_WINDOW_FILLET))
    for i in range(n):
        web = web.cut(_turn(window, 360.0 / n * (i + 0.5)))

    hub = cyl(2.0 * hr, hy0, hy1)
    body = ring.union(web).union(hub)

    # Accent-ring leg pockets (hidden by orange rim_ring).
    for a in LEG_DEG:
        body = body.cut(_turn(_ring_leg(0.15), a))

    # Decorative groove on outer hub face (matches front_hub_cap visual language).
    body = body.cut(cyl(25.0, hy1 - 0.6, hy1 + 1.0).cut(cyl(23.0, hy1 - 0.6, hy1 + 1.0)))

    # 12.30 mm AF hex drive pocket (open inboard), M3 clearance bore, and recessed washer seat.
    hex_af = p.REAR_HUB_HEX_AF + 2.0 * p.REAR_HUB_HEX_CLEAR     # 12.30 mm
    body = body.cut(hex_prism(hex_af, hy0 - 1.0, HEX_POCKET_Y1))
    body = body.cut(cyl(p.M3_CLEAR, hy0 - 1.0, hy1 + 1.0))
    body = body.cut(cyl(WASHER_RECESS_D, WASHER_Y0, hy1 + 1.0))
    return body


def rear_hub_washer():
    """Corner frame: recessed 12 mm printed washer under the single M3x20 rear wheel screw."""
    return cyl(p.REAR_HUB_WASHER_OD, WASHER_Y0, WASHER_Y1).cut(
        cyl(p.M3_CLEAR, WASHER_Y0 - 1.0, WASHER_Y1 + 1.0))


# --- Assembly placement & fasteners ---------------------------------------------

def place_rear_wheel(shape, side=1, bump=0.0):
    """Place a corner-frame wheel solid onto the rear live axle (+1 left, -1 right) at `bump`."""
    if side < 0:
        shape = shape.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 180.0)
    return place_on_rear_axle(shape.translate((0.0, side * HALF_TRACK, 0.0)), bump)


_CACHE = {}


def _part(fn, *args):
    key = (fn.__module__, fn.__name__, args)
    if key not in _CACHE:
        _CACHE[key] = fn(*args)
    return _CACHE[key]


def rear_axle_parts(bump=0.0, motor_deg=0.0):
    """Complete rear live-axle assembly in the rear frame: [(name, colour, shape)]."""
    ox, oz = p.AXLE_SHAFT_XZ
    lx, lz = p.LAYSHAFT_XZ
    mx, mz = p.MOTOR_SHAFT_XZ

    # Exact kinematic phasing through both stages.
    lay_deg = gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.MOTOR_SHAFT_XZ, p.LAYSHAFT_XZ, motor_deg)
    out_deg = gears.mesh_phase_deg(p.GEAR_Z_DRIVE, p.GEAR_Z_DRIVEN, p.LAYSHAFT_XZ, p.AXLE_SHAFT_XZ, lay_deg)

    g1 = rot_y_ccw(_part(gears.gear_stage1_drive), motor_deg).translate((mx, 0.0, mz))
    g_lay = rot_y_ccw(_part(gears.compound_laygear), lay_deg).translate((lx, 0.0, lz))
    g2 = rot_y_ccw(_part(gears.gear_stage2_output), out_deg).translate((ox, 0.0, oz))

    sleeve = _part(rear_axle_sleeve)
    bushing = _part(rear_bushing)
    clip = _part(rear_axle_clip)
    rim = _part(rear_rim)
    washer = _part(rear_hub_washer)

    raw = [
        ("n20_motor", "metal", n20_motor(shaft_deg=motor_deg)),
        ("rear_gearbox_body", MATERIAL["rear_gearbox_body"][1], _part(rear_gearbox_body)),
        ("rear_gearbox_cover", MATERIAL["rear_gearbox_cover"][1], _part(rear_gearbox_cover)),
        ("gear_stage1_drive", gears.MATERIAL["gear_stage1_drive"][1], g1),
        ("compound_laygear", gears.MATERIAL["compound_laygear"][1], g_lay),
        ("gear_stage2_output", gears.MATERIAL["gear_stage2_output"][1], g2),
        ("left/rear_trailing_arm_left", MATERIAL["rear_trailing_arm_left"][1], _part(rear_trailing_arm_left)),
        ("right/rear_trailing_arm_right", MATERIAL["rear_trailing_arm_right"][1], _part(rear_trailing_arm_right)),
        ("left/rear_half_shaft_left", MATERIAL["rear_half_shaft_left"][1],
         rot_y_ccw(_part(rear_half_shaft_left), out_deg)),
        ("right/rear_half_shaft_right", MATERIAL["rear_half_shaft_right"][1],
         rot_y_ccw(_part(rear_half_shaft_right), out_deg)),
        ("left/rear_axle_sleeve", MATERIAL["rear_axle_sleeve"][1], rot_y_ccw(sleeve, out_deg)),
        ("right/rear_axle_sleeve", MATERIAL["rear_axle_sleeve"][1], rot_y_ccw(sleeve.mirror("XZ"), out_deg)),
        ("left/rear_bushing", MATERIAL["rear_bushing"][1], bushing),
        ("right/rear_bushing", MATERIAL["rear_bushing"][1], bushing.mirror("XZ")),
        ("left/rear_axle_clip", MATERIAL["rear_axle_clip"][1], clip),
        ("right/rear_axle_clip", MATERIAL["rear_axle_clip"][1], clip.mirror("XZ")),
        ("left/rear_rim", MATERIAL["rear_rim"][1],
         rot_y_ccw(rim.translate((0.0, HALF_TRACK, 0.0)), out_deg)),
        ("right/rear_rim", MATERIAL["rear_rim"][1],
         rot_y_ccw(rim.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 180.0).translate((0.0, -HALF_TRACK, 0.0)), out_deg)),
        ("left/rear_hub_washer", MATERIAL["rear_hub_washer"][1],
         rot_y_ccw(washer.translate((0.0, HALF_TRACK, 0.0)), out_deg)),
        ("right/rear_hub_washer", MATERIAL["rear_hub_washer"][1],
         rot_y_ccw(washer.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 180.0).translate((0.0, -HALF_TRACK, 0.0)), out_deg)),
    ]
    return [(n, c, place_on_rear_axle(s, bump)) for n, c, s in raw]


def rear_screws(bump=0.0):
    """Every fastener of the live rear axle in the rear frame: [(name, solid)]."""
    lx, lz = p.LAYSHAFT_XZ
    sx, _, sz = p.REAR_SHOCK_LOWER
    cov_seat = p.POD_COVER_Y[1]                     # +16.35 mm
    wheel_seat = HALF_TRACK + WASHER_Y1             # 113.50 mm

    raw = [
        ("screw_M3x30_layshaft", _screw(30.0, "-y", cov_seat, (lx, lz))),
    ]
    for i, (cx, cz) in enumerate(COVER_SCREWS):
        raw.append((f"screw_M3x12_cover{i}", _screw(12.0, "-y", cov_seat, (cx, cz))))
    for side, tag in ((1, "left"), (-1, "right")):
        ax = "-y" if side > 0 else "y"
        for i, (cx, cz) in enumerate(FLANGE_BOLTS):
            raw.append((f"{tag}/screw_M3x20_flange{i}", _screw(20.0, ax, side * FLANGE_SEAT_Y, (cx, cz))))
        raw.append((f"{tag}/screw_M3x20_wheel", _screw(20.0, ax, side * wheel_seat, (0.0, 0.0))))
        raw.append((f"{tag}/screw_M3x20_shock_lower", _screw(20.0, ax, side * SHOCK_SEAT_Y, (sx, sz))))
    return [(n, place_on_rear_axle(s, bump)) for n, s in raw]


# Convenience aliases
gearbox_body = rear_gearbox_body
gearbox_cover = rear_gearbox_cover

# --- Print data -----------------------------------------------------------------

PRINTED = {
    "rear_gearbox_body": rear_gearbox_body,
    "rear_gearbox_cover": rear_gearbox_cover,
    "rear_trailing_arm_left": rear_trailing_arm_left,
    "rear_trailing_arm_right": rear_trailing_arm_right,
    "rear_half_shaft_left": rear_half_shaft_left,
    "rear_half_shaft_right": rear_half_shaft_right,
    "rear_axle_sleeve": rear_axle_sleeve,
    "rear_bushing": rear_bushing,
    "rear_axle_clip": rear_axle_clip,
    "rear_rim": rear_rim,
    "rear_hub_washer": rear_hub_washer,
}
PRINT_POSE = {
    "rear_gearbox_body": _y_up,
    "rear_gearbox_cover": _y_down,
    "rear_trailing_arm_left": on_bed,
    "rear_trailing_arm_right": on_bed,
    "rear_half_shaft_left": on_bed,
    "rear_half_shaft_right": on_bed,
    "rear_axle_sleeve": _y_up,
    "rear_bushing": _y_up,
    "rear_axle_clip": _y_up,
    "rear_rim": _y_down,
    "rear_hub_washer": _y_down,
}
MATERIAL = {n: ("PETG", "charcoal") for n in PRINTED} | {"rear_axle_clip": ("PETG", "orange")}
QTY = {
    "rear_gearbox_body": 1,
    "rear_gearbox_cover": 1,
    "rear_trailing_arm_left": 1,
    "rear_trailing_arm_right": 1,
    "rear_half_shaft_left": 1,
    "rear_half_shaft_right": 1,
    "rear_axle_sleeve": 2,
    "rear_bushing": 2,
    "rear_axle_clip": 2,
    "rear_rim": 2,
    "rear_hub_washer": 2,
}
BOUGHT = {"n20_motor": n20_motor}

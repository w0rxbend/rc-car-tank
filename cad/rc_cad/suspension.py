"""Front double-wishbone suspension & steering + rear live-axle trailing-arm shock kinematics.

Frames are described in params.py:
  - Front suspension parts are in the front axle frame, +Y (left) side, static ride.
  - Right front side: c_hub turns 180 deg about X, shocks and tie rods 180 deg about Z;
    wishbones have mirrored STLs.
  - Rear trailing-arm kinematics and rear shock placement are in the rear frame
    (X forward, Y left, Z up, origin at rear live-axle static centre).
  - Shocks (shock_rod, shock_tube, shock_spring) are shared identically across all 4 corners.
"""
import math

import cadquery as cq
from . import front_corner, params as p
from .front_corner import block, on_bed, vcyl

HALF_TRACK = p.TRACK / 2

# --- Hub (private) ---
HUB_PIN_Y, HUB_PIN_Z = p.LOWER_OUTER[0] - HALF_TRACK, -p.LOWER_OUTER[1]
HUB_POCKET_R = 5.1          # room for the arm ears to swing
HUB_WALL_Y = -26.3          # wall outboard of the ears

# --- Arms (private) ---
ARM_BOTTOM = -p.JOURNAL_FLAT / 2    # one flat print face for journals, plate and ears
ARM_TOP = ARM_BOTTOM + p.ARM_T
ARM_END = 7.8               # plate stops this far from the outer pin: clears the hub block
LUG_NEAR_T = p.SHOCK_LUG_T
LUG_FAR_T = 9.1             # blind: hides the tip of the M3x20
EAR_SKIN = 0.6              # the far ear is this much longer and blind: hides the tip of the M3x30
TIE_KEY_W, TIE_KEY_Y = 3.4, (2.6, 9.0)      # service slot in the upper arm, Y from its inner pivot
WIRE_CLIP = (4.0, 1.7, 3.0, 0.8)    # channel width, depth, mouth width, mouth depth

# --- Shock (private), measured from the lower eye at full droop ---
ROD_FLAT = 3.0
EAR_Z = (49.0, 52.0)
EAR_X_LOCAL = (-ROD_FLAT, 1.2)      # one-sided, so the ears lie on the bed with the rod
EAR_CLEAR = 0.25
TURN_LIFT = 3.0             # close by this much, then turn the rod 90 deg
PERCH_HALF_Y = 9.5          # the spring rests on its two webs either side of the rod slot
MOUTH_FLANGE_T = 3.0
SPRING_TIP = 0.4            # half height of the cavity at its tips
SPRING_SLOT_SHIFT = 0.5     # puts the roofed slot around the bayonet ears

# --- Tie rod (private) ---
EYE_TILT = 19.0             # deg, needed at +14 mm travel with full steering
EYE_T = 3.5                 # inside the 5 mm slot under the screw head
TONGUE_Z = p.TIE_INNER[2] - p.TIE_EYE_T / 2

# --- Rack, saver, horn (private) ---
SAVER_X = sum(p.RACK_X) / 2
SAVER_Z0 = p.RACK_Z[1] - 6.8    # pocket floor
PRONG_W, PRONG_T = 6.0, 3.0
CARRIER_HALF_Y = 18.0
HORN = dict(hub_d=7.2, hub_z=8.4, root_w=6.0, tip_w=4.6, screw_d=2.6, head_d=5.5)   # MEASURE


# --- Small geometry helpers ---------------------------------------------------

def xcyl(d, x0, x1, y=0.0, z=0.0):
    return cq.Workplane("YZ", origin=(x0, y, z)).circle(d / 2).extrude(x1 - x0)


def rot_x(shape, deg, y=0.0, z=0.0):
    return shape.rotate((0, y, z), (1, y, z), deg)


def turned_z(shape):
    """The same part on the right-hand side of the car."""
    return shape.rotate((0, 0, 0), (0, 0, 1), 180)


def _poly_x(points, x0, x1):
    """(y, z) polygon extruded along X."""
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(points).close().extrude(x1 - x0)


def _poly_y(points, half_y):
    """(x, z) polygon extruded along Y, symmetric."""
    return cq.Workplane("XZ").polyline(points).close().extrude(half_y, both=True)


# --- Front wishbone & steering kinematics -------------------------------------

def _rot(y, z, a):
    return y * math.cos(a) - z * math.sin(a), y * math.sin(a) + z * math.cos(a)


def _bisect(f, lo, hi):
    f_lo = f(lo)
    if f_lo * f(hi) > 0:
        raise ValueError("pose is outside the linkage range")
    for _ in range(70):
        mid = (lo + hi) / 2
        if (f(mid) > 0) == (f_lo > 0):
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def _tilt_and_lower(lower):
    """Hub tilt (rad, about X) and lower outer point for a lower-arm rotation."""
    ly, lz = p.LOWER_INNER
    dy, dz = _rot(p.LOWER_OUTER[0] - ly, p.LOWER_OUTER[1] - lz, lower)
    by, bz = ly + dy, lz + dz
    span = p.UPPER_OUTER[0] - p.LOWER_OUTER[0], p.UPPER_OUTER[1] - p.LOWER_OUTER[1]
    length = math.dist(p.UPPER_INNER, p.UPPER_OUTER)

    def err(tilt):
        uy, uz = _rot(*span, tilt)
        return math.dist((by + uy, bz + uz), p.UPPER_INNER) - length
    return _bisect(err, -0.3, 0.3), (by, bz)


def _hub_point(pose_tilt, base, y, z):
    dy, dz = _rot(y - p.LOWER_OUTER[0], z - p.LOWER_OUTER[1], pose_tilt)
    return base[0] + dy, base[1] + dz


def solve_pose(bump, rack=0.0):
    """Front left (+Y) corner. Angles in degrees relative to static; toe positive = turned left."""
    def height(a):
        tilt, base = _tilt_and_lower(a)
        return _hub_point(tilt, base, HALF_TRACK, 0)[1] - bump
    lower = _bisect(height, -0.4, 0.4)
    tilt, base = _tilt_and_lower(lower)
    wheel = _hub_point(tilt, base, HALF_TRACK, 0)
    up = _hub_point(tilt, base, *p.UPPER_OUTER)
    ui, uo = p.UPPER_INNER, p.UPPER_OUTER
    upper = (math.atan2(up[1] - ui[1], up[0] - ui[0])
             - math.atan2(uo[1] - ui[1], uo[0] - ui[0]))

    kp = HALF_TRACK + p.PIVOT_Y
    ox, oy, oz = p.TIE_OUTER
    inner = (p.TIE_INNER[0], p.TIE_INNER[1] + rack, p.TIE_INNER[2])
    length = math.dist(p.TIE_INNER, p.TIE_OUTER)

    def outer(steer):
        x = ox * math.cos(steer) - (oy - kp) * math.sin(steer)
        y = kp + ox * math.sin(steer) + (oy - kp) * math.cos(steer)
        return (x, *_hub_point(tilt, base, y, oz))
    steer = _bisect(lambda s: math.dist(outer(s), inner) - length, -0.6, 0.6)

    dy, dz = _rot(p.SHOCK_LOWER[0] - p.LOWER_INNER[0], p.SHOCK_LOWER[1] - p.LOWER_INNER[1], lower)
    eye = p.LOWER_INNER[0] + dy, p.LOWER_INNER[1] + dz
    return {"y": wheel[0], "z": wheel[1], "camber": -math.degrees(tilt), "toe": math.degrees(steer),
            "lower_deg": math.degrees(lower), "upper_deg": math.degrees(upper),
            "shock_len": math.dist(eye, p.SHOCK_UPPER),
            # extra keys used to place the solids
            "tilt": math.degrees(tilt), "lower_outer": base, "shock_eye": eye,
            "tie_inner": inner, "tie_outer": outer(steer)}


# --- Rear live-axle trailing-arm kinematics -----------------------------------

def solve_rear_pose(bump=0.0):
    """Rigid rear live-axle trailing-arm pose in the rear frame.

    Hinged at REAR_PIVOT_XZ parallel to Y; positive pitch_deg moves the rear axle up (+Z).
    """
    px, pz = p.REAR_PIVOT_XZ
    phi = math.atan2(-pz, px)
    val = (bump - pz) / p.REAR_ARM_LEN
    if abs(val) > 1.0:
        raise ValueError("rear bump is outside the trailing-arm range")
    pitch = math.asin(val) - phi
    cp, sp = math.cos(pitch), math.sin(pitch)
    wx = px + (-px) * cp + (-pz) * sp
    wz = pz - (-px) * sp + (-pz) * cp

    lx0, ly0, lz0 = p.REAR_SHOCK_LOWER
    ux, uy, uz = p.REAR_SHOCK_UPPER
    dx, dz = lx0 - px, lz0 - pz
    ex = px + dx * cp + dz * sp
    ez = pz - dx * sp + dz * cp
    shock_len = math.hypot(ux - ex, uz - ez)
    shock_angle = math.degrees(math.atan2(ux - ex, uz - ez))
    return {
        "x": wx,
        "z": wz,
        "pitch_deg": math.degrees(pitch),
        "shock_eye": (ex, ly0, ez),
        "shock_len": shock_len,
        "shock_angle_deg": shock_angle,
    }


def place_rear_pod(shape, pose):
    """Move a rear live-axle solid from static rear frame to its pitched pose."""
    px, pz = p.REAR_PIVOT_XZ
    return shape.rotate((px, 0, pz), (px, 1, pz), pose["pitch_deg"])


def place_rear_shock(shape, pose, side=1, upper=False):
    """Shock-local solid to the rear frame at |Y| = REAR_ARM_Y with eyes strictly parallel to Y."""
    if upper:
        shape = shape.translate((0, 0, pose["shock_len"] - p.SHOCK_LEN_DROOP))
    ex, ey, ez = pose["shock_eye"]
    # Rotate +-90 deg about Z so the shock eye pin axis (local X) becomes parallel to Y (zero binding).
    shape = shape.rotate((0, 0, 0), (0, 0, 1), 90 if side > 0 else -90)
    shape = shape.rotate((0, 0, 0), (0, 1, 0), pose["shock_angle_deg"])
    return shape.translate((ex, side * ey, ez))


# --- Front C-hub --------------------------------------------------------------

def _soften_hub(body):
    """Break the outer edges, except on the +X print face. Only removes material, so no gap gets smaller."""
    for f in (">Z", "<Z"):
        rim = [e for e in body.faces(f).edges().vals()
               if e.BoundingBox().xmin < p.HUB_POST_X[1] - 4.5 and e.Length() > 2.5]
        body = body.newObject(rim).chamfer(p.EDGE)
    return body


def c_hub():
    """Corner frame. One post on +X; its flat +X face goes on the bed."""
    x0, x1 = p.HUB_POST_X
    y0, y1 = min(p.HUB_POST_Y[0], p.HUB_BLOCK_Y[0]), p.HUB_POST_Y[1]
    half = p.HUB_FORK_W / 2
    body = block((x0, x1), (y0, y1), (-p.HUB_FORK_Z[1], p.HUB_FORK_Z[1])).edges("|Z and <X").chamfer(1.5)
    by, bz, bx = p.HUB_BLOCK_Y, p.HUB_BLOCK_Z, p.HUB_BLOCK_HALF_X
    for s in (1, -1):
        def zz(a, b):
            return tuple(sorted((s * a, s * b)))
        # Fork reaches the bed plane, then tapers at 45 deg to the pin boss: no supports.
        z = zz(*p.HUB_FORK_Z)
        fork = (cq.Workplane("XY", origin=(0, 0, z[0]))
                .polyline([(-half, y0), (x1, y0), (x1, p.PIVOT_Y - 4), (half, p.PIVOT_Y + 5),
                           (0, p.PIVOT_Y + 5), (-half, p.PIVOT_Y)]).close().extrude(z[1] - z[0]))
        # The rim edge swings past this corner at full steering.
        c, top = 4.2, p.HUB_FORK_Z[1]
        fork = fork.cut(_poly_y([(x1 - c, s * (top + .01)), (x1 + .01, s * (top + .01)), (x1 + .01, s * (top - c))],
                                15).translate((0, y1 + 14.5, 0)))
        fork = fork.union(vcyl(2 * half, 0, p.PIVOT_Y, *z))
        hinge = block((-bx, bx), by, zz(*bz)).edges("|X").edges("<Y").fillet(2.0)
        wall = block((x0, x1), (y1 - 0.5, HUB_WALL_Y), zz(9.0, p.HUB_FORK_Z[0] + 0.1))
        # 45 deg web between the hinge block and the post.
        web = _poly_y([(x0 + 1, s * 5.0), (x0, s * 5.0), (-4.5, s * 14.5), (x0 + 1, s * 14.5)],
                      (by[1] - by[0]) / 2).translate((0, sum(by) / 2, 0))
        body = body.union(fork).union(hinge).union(wall).union(web)
    body = _soften_hub(body)
    # Stop pad, trimmed to the upright's end face at HUB_STOP_DEG, so the faces meet flat.
    pad = block((2.0, 5.05), (y0, -22.0), (-6.0, 6.0))
    face = block((-40, p.SHOULDER_D / 2), (p.TUBE_Y_IN, 20), (-10, 10))
    body = body.union(pad.cut(front_corner.steer(face, -p.HUB_STOP_DEG)))
    for s in (1, -1):
        z = s * HUB_PIN_Z
        # The ears swing here: a round pocket, open inboard.
        for side in (1, -1):
            xs = tuple(sorted((side * bx, side * (x1 + 6))))
            body = body.cut(xcyl(2 * HUB_POCKET_R, *xs, HUB_PIN_Y, z))
            r = HUB_POCKET_R
            # Flared inboard: the arm plate points down here at full bump.
            body = body.cut(_poly_x([(HUB_PIN_Y, z + r), (HUB_PIN_Y, z - r), (y0 - 1, z - r - 1.6 * (s > 0)),
                                     (y0 - 5, z - r), (y0 - 5, z + r), (y0 - 1, z + r + 1.6 * (s < 0))], *xs))
        body = body.cut(xcyl(p.M3_PIVOT, -20, 20, HUB_PIN_Y, z))
        body = body.cut(vcyl(p.M3_PIVOT, 0, p.PIVOT_Y, *sorted((s * 20, s * 30))))
    return body


# --- Front wishbones ----------------------------------------------------------

def _arm_plate(length, window):
    """Arm in its own plane: inner axis = X axis, outer pin at y = length.

    window = ((y0, y1), half width, y where the outer edge starts to taper).
    """
    base, (e0, e1) = p.ARM_BASE_HALF_X, p.EAR_X
    z0, t = ARM_BOTTOM, p.ARM_T
    y_end = length - ARM_END
    y_side = length - 5.0           # beyond this the M3x30 head needs a flat side
    (w0, w1), hx, y_taper = window
    # Main plate, straight to the taper so the shock window keeps full rails.
    plate = (cq.Workplane("XY", origin=(0, 0, z0))
             .polyline([(-base, 0), (base, 0), (base, y_taper), (e1, y_side), (e1, length),
                        (-e1, length), (-e1, y_side), (-base, y_taper)]).close().extrude(t))
    for pt, r in (((base, y_taper), 8.0), ((e1, y_side), 5.0)):
        for s in (1, -1):
            plate = plate.edges(cq.selectors.NearestToPointSelector((s * pt[0], pt[1], z0 + t / 2))).fillet(r)
    # Room for the hub block between the ears.
    plate = plate.cut(block((-e0, e0), (y_end, length + 1), (z0 - 1, z0 + t + 1)))
    # Round the inner edge so the arm turns inside PIVOT_BAR_R.
    r = p.PIVOT_BAR_R
    plate = plate.cut(block((-base - 1, base + 1), (-r - 1, 0), (-10, 10)))
    bar = xcyl(2 * r, -base, base).intersect(block((-50, 50), (-r, r), (z0, -z0)))
    body = plate.union(bar)
    j0, j1 = p.JOURNAL_X
    for s in (1, -1):
        j = xcyl(p.JOURNAL_D, *sorted((s * (j0 - 2), s * j1))).faces("|X").chamfer(0.5)
        body = body.union(j.intersect(block((-50, 50), (-9, 9), (z0, -z0))))
        xs = tuple(sorted((s * e0, s * e1 + EAR_SKIN * (s > 0))))
        ear = xcyl(p.EAR_D, *xs, length, 0).union(
            block(xs, (y_end - 0.5, length), (z0, 2.5)))
        ear = ear.intersect(block((-50, 50), (0, length + 9), (z0, 9)))
        body = body.union(ear)
    body = body.cut(cq.Workplane("XY", origin=(0, (w0 + w1) / 2, -10))
                    .rect(2 * hx, w1 - w0).extrude(20).edges("|Z").fillet(p.R_SMALL))
    # M3x30: head at -X, turns in the hub block, cuts its thread in the +X ear.
    body = body.cut(xcyl(p.M3_PIVOT, -30, 0, length, 0)).cut(xcyl(p.M3_PILOT, 0, e1 - .3, length, 0))
    return body


def _place_arm(shape, inner, outer):
    a = math.degrees(math.atan2(outer[1] - inner[1], outer[0] - inner[0]))
    return rot_x(shape, a).translate((0, *inner))


def _arm_flat(inner, outer):
    a = math.degrees(math.atan2(outer[1] - inner[1], outer[0] - inner[0]))
    return lambda s: on_bed(rot_x(s.translate((0, -inner[0], -inner[1])), -a))


def upper_arm():
    inner, outer = p.UPPER_INNER, p.UPPER_OUTER
    length = math.dist(inner, outer)
    w0, w1 = (y - inner[0] for y in p.UPPER_WINDOW_Y)
    w1 += 0.8                   # the spring leans outboard at full droop
    taper = 26.0
    arm = _arm_plate(length, ((w0, w1), p.UPPER_WINDOW_HALF_X, taper))
    hx, z0 = p.UPPER_WINDOW_HALF_X - 1.0, ARM_BOTTOM
    arm = arm.cut(_poly_x([(w1 - 1, z0 - .01), (w1 + 2.7, z0 - .01), (w1, z0 + 4.5), (w1 - 1, z0 + 4.5)], -hx, hx))
    cw, cd, mw, md = WIRE_CLIP
    x = (p.UPPER_WINDOW_HALF_X + p.ARM_BASE_HALF_X) / 2
    ky0, ky1 = TIE_KEY_Y
    for s in (1, -1):
        # Key slot beside the window: reaches the inner tie-rod screw once the rack is slid outboard.
        kx = s * abs(p.TIE_INNER[0])
        arm = arm.cut(block((kx - TIE_KEY_W / 2, kx + TIE_KEY_W / 2), (ky0, ky1), (-9, 9)).edges("|Z").fillet(1.5))
        for w, z0, z1 in ((mw, -5, ARM_BOTTOM + md + .01), (cw, ARM_BOTTOM + md, ARM_BOTTOM + md + cd)):
            arm = arm.cut(block((s * x - w / 2, s * x + w / 2), (ky1 + 1.5, taper), (z0, z1)))
    return _place_arm(arm, inner, outer)


def lower_arm():
    inner, outer = p.LOWER_INNER, p.LOWER_OUTER
    length = math.dist(inner, outer)
    arm = _arm_plate(length, ((7.0, 24.0), 13.5, 24.5))
    # Shock lugs, in the arm's own plane.
    a = math.atan2(outer[1] - inner[1], outer[0] - inner[0])
    ey, ez = _rot(p.SHOCK_LOWER[0] - inner[0], p.SHOCK_LOWER[1] - inner[1], -a)
    gap, r = p.SHOCK_LUG_GAP / 2, p.SHOCK_EYE_D / 2
    for x0, x1 in ((-gap - LUG_NEAR_T, -gap), (gap, gap + LUG_FAR_T)):
        lug = _poly_x([(ey - r - 3, 0), (ey - r, ez), (ey + r, ez), (ey + r + 1.0, 0)], x0, x1)
        arm = arm.union(lug.union(xcyl(2 * r, x0, x1, ey, ez)))
    arm = arm.cut(xcyl(p.M3_CLEAR, -30, 0, ey, ez)).cut(xcyl(p.M3_PILOT, 0, gap + LUG_FAR_T - .8, ey, ez))
    return _place_arm(arm, inner, outer)


def mirrored(shape):
    """Right-hand arm: every screw head faces the cabin and every blind ear faces out."""
    return shape.mirror("XZ")


def lower_arm_mirrored():
    return mirrored(lower_arm())


def upper_arm_mirrored():
    return mirrored(upper_arm())


# --- Shared TPU springs (front & rear shocks + front servo saver) -------------

def _oval(hc, ht, xe, xt, b):
    """Leaf outline: height hc over the node, falling to ht, rounded at the tips."""
    n = p.SPRING_NODE / 2
    return (cq.Workplane("XZ").moveTo(-n, hc).lineTo(n, hc).lineTo(xe, ht)
            .threePointArc((xt, 0), (xe, -ht)).lineTo(n, -hc).lineTo(-n, -hc)
            .lineTo(-xe, -ht).threePointArc((-xt, 0), (-xe, ht)).close().extrude(b / 2, both=True))


def _spring(gaps, t, a, b):
    """Ovals stacked along +Z from z = 0, span along X, depth b along Y (centred)."""
    solid, z, xt = None, 0.0, a + t / 2
    for g in gaps:
        h = g / 2
        # Outer tips are only a little over t high, so stacked tips do not touch before the nodes close.
        cell = _oval(h + t, min(h, 0.16) + t, xt - 1.5, xt, b)
        if g > 0.1:
            cell = cell.cut(_oval(h, min(h * .8, SPRING_TIP), xt - t - SPRING_TIP, xt - t, b + 2))
        cell = cell.translate((0, 0, z + h + t))
        solid = cell if solid is None else solid.union(cell)
        z += g + 2 * t
    return solid


def _closed_gaps(gaps, closing):
    """Equal force on every oval: they close together until each one goes solid."""
    lo = _bisect(lambda d: sum(min(d, g) for g in gaps) - closing, 0.0, max(gaps) + 1e-6)
    return [g - min(lo, g) for g in gaps]


def shock_spring(t=p.SPRING_T, b=p.SPRING_B, closing=0.0):
    """Shock-local frame, lower seat at SHOCK_PERCH. SPRING_T is the one tuning parameter."""
    gaps = _closed_gaps(p.SPRING_GAPS, closing) if closing else p.SPRING_GAPS
    s = _spring(gaps, t, p.SPRING_A, b).translate((0, 0, p.SHOCK_PERCH))
    # Slot for rod and bayonet ears; the 45 deg roof points up when printed.
    w, h = p.SPRING_HOLE_W / 2, p.SPRING_HOLE_H
    y0 = -h / 2 + SPRING_SLOT_SHIFT
    y1 = y0 + h - w
    slot = (cq.Workplane("XY").polyline([(-w, y0), (w, y0), (w, y1), (0, y1 + w), (-w, y1)])
            .close().extrude(100))
    return s.cut(slot)


def saver_spring(t=p.SAVER_T, closing=0.0):
    """Front axle frame, compresses along Y, centred in the rack pocket (free length unless closed)."""
    gaps = _closed_gaps(p.SAVER_GAPS, closing) if closing else p.SAVER_GAPS
    free = sum(p.SAVER_GAPS) + 2 * len(p.SAVER_GAPS) * t - closing
    s = _spring(gaps, t, p.SAVER_A, p.SAVER_H).translate((0, 0, -free / 2))
    return rot_x(s, 90).translate((SAVER_X, 0, SAVER_Z0 + 0.1 + p.SAVER_H / 2))


# --- Shared shock body (used on all 4 corners) --------------------------------

def tube_mouth(t=p.SPRING_T):
    """Tube mouth from the lower eye at full droop, for a given spring thickness."""
    return p.SHOCK_PERCH + sum(p.SPRING_GAPS) + 2 * len(p.SPRING_GAPS) * t - p.SPRING_PRELOAD


def shock_rod():
    r, f = p.SHOCK_ROD_D / 2, ROD_FLAT
    tip = p.SHOCK_ROD_TIP
    rod = vcyl(2 * r, 0, 0, p.SHOCK_PERCH - 1, tip).faces(">Z").chamfer(1.5)
    e = p.SHOCK_EYE_D / 2
    ears = vcyl(2 * p.SHOCK_EAR_R, 0, 0, *EAR_Z).intersect(block(EAR_X_LOCAL, (-9, 9), (0, 99)))
    seat, top = PERCH_HALF_Y, p.SHOCK_PERCH
    neck = _poly_x([(-e, 0), (-e, 3), (-seat, 7.0), (-seat, top), (seat, top), (seat, 7.0), (e, 3), (e, 0)],
                   -f, f)
    body = rod.union(ears).union(neck).union(xcyl(p.SHOCK_EYE_D, -f, f))
    body = body.intersect(block((-f, f), (-20, 20), (-20, 80)))
    return body.cut(xcyl(p.M3_PIVOT, -9, 9))


def shock_tube(t=p.SPRING_T):
    """Drawn at full droop. Its length follows the spring thickness t."""
    top = p.SHOCK_LEN_DROOP
    mouth = tube_mouth(t)
    ro, rb, re = p.SHOCK_TUBE_OD / 2, p.SHOCK_TUBE_ID / 2, p.SHOCK_EAR_R + EAR_CLEAR
    c, eye_r = EAR_CLEAR, p.SHOCK_EYE_D / 2
    body = vcyl(2 * ro, 0, 0, mouth, top - 2.0)
    # Slim down to the eye so the tube clears the deck lugs.
    body = body.intersect(_poly_y([(-ro, 0), (ro, 0), (ro, top - 10.2), (ROD_FLAT, top - 5.2),
                                   (ROD_FLAT, top + 9), (-ROD_FLAT, top + 9), (-ROD_FLAT, top - 5.2),
                                   (-ro, top - 10.2)], 20))
    body = body.intersect(_poly_x([(-ro, 0), (ro, 0), (ro, top - 5.0), (eye_r, top - 3.0), (eye_r, top),
                                   (-eye_r, top), (-eye_r, top - 3.0), (-ro, top - 5.0)], -20, 20))
    body = body.union(xcyl(p.SHOCK_EYE_D, -ROD_FLAT, ROD_FLAT, 0, top))
    # Flange over both spring webs, also the print foot.
    flange = _poly_x([(-PERCH_HALF_Y, mouth), (PERCH_HALF_Y, mouth), (PERCH_HALF_Y, mouth + 1.2),
                      (ro - 0.5, mouth + 1.2 + PERCH_HALF_Y - ro + 0.5),
                      (-ro + 0.5, mouth + 1.2 + PERCH_HALF_Y - ro + 0.5), (-PERCH_HALF_Y, mouth + 1.2)],
                     -4.5, 4.5)
    body = body.union(flange)
    # Bore, ending in a cone over the rod tip.
    bore = vcyl(2 * rb, 0, 0, mouth - 1, top - 7.4).union(
        cq.Workplane("XZ").polyline([(0, top - 7.5), (rb, top - 7.5), (1.7, top - 7.5 + rb - 1.7),
                                     (0, top - 7.5 + rb - 1.7)]).close().revolve(360, (0, 0, 0), (0, 1, 0)))
    z0, z1 = EAR_Z
    # Bayonet: ears enter along +-X, turn above the ledge, then run in +-Y slots.
    ears = vcyl(2 * re, 0, 0, mouth - 1, top - 6.8)
    ex0, ex1 = EAR_X_LOCAL[0] - c, EAR_X_LOCAL[1] + c
    turn_top = z1 + TURN_LIFT + 0.6
    entry = ears.intersect(block((-9, 9), (ex0, ex1), (0, turn_top)))
    slot = ears.intersect(block((ex0, ex1), (-9, 9), (z0 - 0.2, 99)))
    room = vcyl(2 * re, 0, 0, z0 + TURN_LIFT - 0.4, turn_top).union(
        cq.Workplane("XY", origin=(0, 0, turn_top)).circle(re).workplane(offset=re - rb).circle(rb).loft())
    body = body.cut(bore).cut(entry).cut(slot).cut(room)
    return body.cut(xcyl(p.M3_PIVOT, -9, 9, 0, top))


# --- Front steering -----------------------------------------------------------

def tie_rod():
    """Own frame: along +X from eye centre to eye centre, Z = screw axis. Flat underside."""
    length = math.dist(p.TIE_INNER, p.TIE_OUTER)
    k = math.tan(math.radians(EYE_TILT))
    h, w = EYE_T / 2, p.TIE_ROD_W / 2
    top = p.TIE_ROD_H / 2
    r_hole = p.M3_PIVOT / 2 + h * k

    def slope(r):
        """Half height of the eye at radius r: a double cone, so it can tilt under the head."""
        return h - (r - r_hole) * k
    cone = (cq.Workplane("XZ")
            .polyline([(0, h), (r_hole, h), (5, slope(5)), (5, -slope(5)), (r_hole, -h), (0, -h)])
            .close().revolve(360, (0, 0, 0), (0, 1, 0)))
    eye = cone.intersect(vcyl(p.TIE_EYE_D, 0, 0, -9, 9))
    hole = (cq.Workplane("XZ")
            .polyline([(0, h + 1), (r_hole + k, h + 1), (p.M3_PIVOT / 2, 0), (r_hole + k, -h - 1), (0, -h - 1)])
            .close().revolve(360, (0, 0, 0), (0, 1, 0)))
    # Bar: rises clear of the steering arm below and of the screw head above.
    x0, x1, reach = 2.8, 4.7, 7.6
    end = [(reach, -h), (reach, -slope(reach)), (x0, -slope(x0)), (x0, slope(x0)), (x1, slope(x1)), (x1, top)]
    bar = _poly_y(end + [(length - x, z) for x, z in reversed(end)], w).edges("|X and >Z").chamfer(0.6)
    body = bar.union(eye).union(eye.translate((length, 0, 0)))
    return body.cut(hole).cut(hole.translate((length, 0, 0)))


def _bar_blank():
    """Rack body and two tie-rod tongues."""
    (x0, x1), (z0, z1), hy = p.RACK_X, p.RACK_Z, p.RACK_HALF_Y
    body = block((x0, x1), (-hy, hy), (z0, z1)).edges("|Z").chamfer(1.0)
    tx, ty, _ = p.TIE_INNER
    for s in (1, -1):
        tongue = block((tx - 4, tx + 4), tuple(sorted((s * (hy - 2), s * ty))), (z0, TONGUE_Z)).union(
            vcyl(8, tx, s * ty, z0, TONGUE_Z))
        # 45 deg underneath: room for the lower arm at full bump and full lock.
        body = body.union(tongue.intersect(_poly_x([(0, z0), (s * (ty + 2.0), z0), (s * (ty + 5.0), z0 + 3.0),
                                                    (s * (ty + 5.0), 9), (0, 9)], -40, 40)))
        body = body.cut(vcyl(p.M3_PILOT, tx, s * ty, z0 - 1, TONGUE_Z + 1))
        # The tie-rod eye swings above the tongue.
        body = body.cut(vcyl(9.6, tx, s * ty, TONGUE_Z, 9))
    return body


def rack():
    """Tray for the preloaded saver spring. Shoulders carry the lower half of the spring ends."""
    body = _bar_blank()
    hx, hy = p.SAVER_A + p.SAVER_T / 2 + 0.2, p.SAVER_LEN / 2
    z1 = p.RACK_Z[1]
    body = body.cut(block((SAVER_X - hx, SAVER_X + hx), (-hy, hy), (SAVER_Z0, 9)))
    px = SAVER_X
    # Slots for the carrier prongs, which push on the upper half.
    end = hy + PRONG_T + p.SAVER_TRAVEL + 0.4
    body = body.cut(block((px - PRONG_W / 2 - p.FIT_SLIDE, px + PRONG_W / 2 + p.FIT_SLIDE), (-end, end), (z1 - 3.4, 9)))
    # Rails beside the carrier: guide it and hold the rack down in its tunnel.
    for s in (1, -1):
        body = body.union(block((p.CARRIER_X[1] + p.FIT_SLIDE, p.RACK_X[1] - 1.0),
                                tuple(sorted((s * (hy + 0.3), s * (p.RACK_HALF_Y - 1.0)))),
                                (z1 - 0.5, p.CARRIER_Z[1])))
    return body


def peg_carrier():
    """Slides on the rack. The horn peg drives its slot; its prongs drive the spring."""
    body = block(p.CARRIER_X, (-CARRIER_HALF_Y, CARRIER_HALF_Y), p.CARRIER_Z).edges("|Z").chamfer(1.0)
    hy = p.SAVER_LEN / 2
    for s in (1, -1):
        body = body.union(block((SAVER_X - PRONG_W / 2, SAVER_X + PRONG_W / 2),
                                tuple(sorted((s * hy, s * (hy + PRONG_T)))), (p.RACK_Z[1] - 3.2, p.CARRIER_Z[0] + 0.2)))
    ax = p.SERVO_AXIS[0]
    far = ax - p.HORN_R
    near = ax - math.sqrt(p.HORN_R ** 2 - p.RACK_OVERTRAVEL ** 2)
    w = p.HORN_PEG_D + 0.3
    slot = (cq.Workplane("XY", origin=((far + near) / 2, 0, 0))
            .slot2D(near - far + w + 0.3, w).extrude(10))
    return body.cut(slot)


def horn_adapter():
    """Cradles the servo's own plastic horn from below. The spline is never printed."""
    ax, ay = p.SERVO_AXIS
    z0, z1 = p.HORN_ADAPTER_Z
    hw, tip = p.HORN_ARM_W / 2, 15.8
    # Local: arm toward -X from the servo axis.
    arm = block((-(tip - hw), 0), (-hw, hw), (z0, z1)).union(vcyl(2 * hw, -(tip - hw), 0, z0, z1))
    body = vcyl(p.HORN_HUB_D, 0, 0, z0, z1).union(arm)
    body = body.union(vcyl(p.HORN_PEG_D, -p.HORN_R, 0, p.CARRIER_Z[0] + 0.1, z0 + 0.2))
    h = HORN
    body = body.cut(vcyl(h["hub_d"], 0, 0, h["hub_z"], z1 + 1))
    # Arm pocket is open at the far end: trim a long horn to 15 mm.
    body = body.cut(cq.Workplane("XY", origin=(0, 0, h["hub_z"]))
                    .polyline([(0, h["root_w"] / 2), (-tip - 1, h["tip_w"] / 2),
                               (-tip - 1, -h["tip_w"] / 2), (0, -h["root_w"] / 2)]).close().extrude(9))
    body = body.cut(vcyl(h["screw_d"], 0, 0, 0, 20)).cut(vcyl(h["head_d"], 0, 0, 0, h["hub_z"] - 1.0))
    return body.translate((ax, ay, 0))


def horn_lift(height):
    """How much higher the horn and its adapter sit with a servo shorter than the tallest clone."""
    return p.SERVO_HEIGHTS[-1] - height


def servo(height=p.SERVO_HEIGHTS[-1]):
    """Bought-part dummy (SG90 envelope), shaft down. height: overall, from the case to the spline tip."""
    x0, x1 = p.SERVO_BODY_X
    w, z = p.SERVO_BODY[1] / 2, p.SERVO_CASE_Z
    mid, ear = (x0 + x1) / 2, p.SERVO_EAR_SPAN / 2
    ax, ay = p.SERVO_AXIS
    body = block((x0, x1), (-w, w), (z, z + p.SERVO_BODY[2]))
    body = body.union(block((mid - ear, mid + ear), (-w, w), (p.SERVO_EAR_Z, p.SERVO_EAR_Z + p.SERVO_EAR_T)))
    body = body.union(vcyl(11.8, ax, ay, z - 4.0, z + 1))
    return body.union(vcyl(4.8, ax, ay, z - p.SERVO_SPLINE_L + horn_lift(height), z))


# --- Coupons ------------------------------------------------------------------

def _dots(n, x, y, z):
    """n small dimples: 1 = smallest size."""
    out = None
    for i in range(n):
        d = vcyl(1.2, x + (i - (n - 1) / 2) * 2.0, y, z - 0.6, z + 1)
        out = d if out is None else out.union(d)
    return out


def coupon_screw():
    """M3 pilot holes 2.4-2.8 mm (car uses 100% M3 fasteners). Dots count up from the smallest."""
    body = block((0, 50), (0, 12), (0, 10)).edges("|Z").chamfer(1.5)
    for i, d in enumerate((2.4, 2.5, 2.6, 2.7, 2.8)):
        x = 5 + 10 * i
        body = body.cut(vcyl(d, x, 6.5, -1, 11)).cut(_dots(i + 1, x, 2.0, 10))
    return body


def coupon_pivot():
    """Arm journal, three slot widths and three turning M3 holes. Snap the thin bridge first."""
    body = block((0, 48), (0, 16), (0, 6))
    for i, c in enumerate((0.2, 0.3, 0.4)):
        w, x = p.JOURNAL_D + c, 9 + 15 * i
        body = body.cut(block((x - w / 2, x + w / 2), (8, 20), (-1, 9))).cut(vcyl(w, x, 8, -1, 9))
        body = body.cut(_dots(i + 1, x, 1.7, 6))
    for i, d in enumerate((3.1, 3.2, 3.3)):
        body = body.union(block((48, 57), (-4 + 8 * i, 4 + 8 * i), (0, 6)))
        body = body.cut(vcyl(d, 52.5, 8 * i, -1, 9)).cut(_dots(i + 1, 52.5, -2.8 + 8 * i, 6))
    j = xcyl(p.JOURNAL_D, 10, 34, 24, p.JOURNAL_FLAT / 2).intersect(block((0, 99), (0, 99), (0, p.JOURNAL_FLAT)))
    return body.union(j).union(block((16, 17.2), (15, 23), (0, .6)))


def coupon_spring():
    """The real shock spring: close it with 300 g and read SPRING_T from the spec table."""
    return shock_spring()


def coupon_saver():
    """The saver spring at double depth, so it stands on its own: close it with 1 kg and read SAVER_T."""
    return rot_x(_spring(p.SAVER_GAPS, p.SAVER_T, p.SAVER_A, 2 * p.SAVER_H), 90)


# --- Assembly helpers ---------------------------------------------------------

def place_corner(shape, pose, side=1):
    """Front wheel or upright from the corner frame to the front axle frame."""
    if side < 0:
        shape = shape.rotate((0, 0, 0), (1, 0, 0), 180)
    k = side * (HALF_TRACK + p.PIVOT_Y)
    shape = shape.translate((0, side * HALF_TRACK, 0)).rotate((0, k, 0), (0, k, 1), side * pose["toe"])
    return _tilt(shape, pose, side)


def place_hub(shape, pose, side=1):
    if side < 0:
        shape = shape.rotate((0, 0, 0), (1, 0, 0), 180)
    return _tilt(shape.translate((0, side * HALF_TRACK, 0)), pose, side)


def _tilt(shape, pose, side):
    ly, lz = p.LOWER_OUTER
    by, bz = pose["lower_outer"]
    return rot_x(shape, side * pose["tilt"], side * ly, lz).translate((0, side * (by - ly), bz - lz))


def place_shock(shape, pose, side=1, upper=False):
    """Shock-local solid to the front axle frame. `upper` parts are drawn at full droop length."""
    if upper:
        shape = shape.translate((0, 0, pose["shock_len"] - p.SHOCK_LEN_DROOP))
    (y0, z0), (y1, z1) = pose["shock_eye"], p.SHOCK_UPPER
    a = math.degrees(math.atan2(y0 - y1, z1 - z0))
    shape = rot_x(shape, a).translate((0, y0, z0))
    return turned_z(shape) if side < 0 else shape


def place_tie_rod(shape, pose, side=1):
    a, b = pose["tie_inner"], pose["tie_outer"]
    if side < 0:
        a, b = ((v[0], -v[1], v[2]) for v in (a, b))
    d = cq.Vector(*b) - cq.Vector(*a)
    plane = cq.Plane(origin=a, xDir=d, normal=cq.Vector(0, 0, 1) - d * (d.z / d.Length ** 2))
    return cq.Workplane(obj=shape.val().moved(plane.location))


_CACHE = {}


def _part(fn, *args):
    key = (fn.__name__, args)
    if key not in _CACHE:
        _CACHE[key] = fn(*args)
    return _CACHE[key]


def front_axle(bump=0.0, rack=0.0):
    """Both front corners, wishbones, shocks and steering in front axle frame: [(name, colour, shape)]."""
    out = []

    def add(name, shape, colour=None):
        out.append((name, colour or MATERIAL[name.split("/")[-1]][1], shape))

    for side, tag in ((1, "left"), (-1, "right")):
        pose = solve_pose(bump, side * rack)
        for n in front_corner.STEERED:
            fn = {**front_corner.PRINTED, **front_corner.BOUGHT}[n]
            colour = "metal" if n == "bearing_6804" else front_corner.MATERIAL[n][1]
            add(f"{tag}/{n}", place_corner(_part(fn), pose, side), colour)
        add(f"{tag}/c_hub", place_hub(_part(c_hub), pose, side))
        for n, fn, inner in (("lower_arm", lower_arm, p.LOWER_INNER), ("upper_arm", upper_arm, p.UPPER_INNER)):
            s = rot_x(_part(fn), pose[n[:5] + "_deg"], *inner)
            add(f"{tag}/{n}", s) if side > 0 else add(f"{tag}/{n}_mirrored", mirrored(s))
        closing = round(p.SHOCK_LEN_DROOP - pose["shock_len"] + p.SPRING_PRELOAD, 3)
        add(f"{tag}/shock_rod", place_shock(_part(shock_rod), pose, side))
        add(f"{tag}/shock_tube", place_shock(_part(shock_tube), pose, side, upper=True))
        add(f"{tag}/shock_spring", place_shock(_part(shock_spring, p.SPRING_T, p.SPRING_B, closing), pose, side))
        add(f"{tag}/tie_rod", place_tie_rod(_part(tie_rod), pose, side))

    shift = (0, rack, 0)
    ax, ay = p.SERVO_AXIS
    add("rack", _part(rack_part).translate(shift))
    add("peg_carrier", _part(peg_carrier).translate(shift))
    add("saver_spring", _part(saver_spring, p.SAVER_T, p.SAVER_PRELOAD).translate(shift))
    add("horn_adapter", _part(horn_adapter).rotate(
        (ax, ay, 0), (ax, ay, 1), -math.degrees(math.asin(rack / p.HORN_R))))
    add("servo", _part(servo), "blue")
    return out


def rear_shocks(bump=0.0):
    """Both rear shocks in the rear frame (exact reuse of front shock STLs): [(name, colour, shape)]."""
    pose = solve_rear_pose(bump)
    closing = round(p.SHOCK_LEN_DROOP - pose["shock_len"] + p.SPRING_PRELOAD, 3)
    out = []
    for side, tag in ((1, "left"), (-1, "right")):
        out.append((f"{tag}/shock_rod", MATERIAL["shock_rod"][1],
                    place_rear_shock(_part(shock_rod), pose, side)))
        out.append((f"{tag}/shock_tube", MATERIAL["shock_tube"][1],
                    place_rear_shock(_part(shock_tube), pose, side, upper=True)))
        out.append((f"{tag}/shock_spring", MATERIAL["shock_spring"][1],
                    place_rear_shock(_part(shock_spring, p.SPRING_T, p.SPRING_B, closing), pose, side)))
    return out


STEERING = ("rack", "peg_carrier", "saver_spring", "horn_adapter", "servo")
rack_part = rack        # `rack` is also an argument name of front_axle()


# --- Print data ---------------------------------------------------------------

def _flipped(s):
    return on_bed(s.rotate((0, 0, 0), (1, 0, 0), 180))


PRINTED = {f.__name__: f for f in (
    c_hub, lower_arm, lower_arm_mirrored, upper_arm, upper_arm_mirrored,
    shock_rod, shock_tube, shock_spring, tie_rod,
    rack, peg_carrier, saver_spring, horn_adapter,
    coupon_screw, coupon_pivot, coupon_spring, coupon_saver)}
PRINT_POSE = {n: on_bed for n in PRINTED} | {
    "c_hub": lambda s: on_bed(s.rotate((0, 0, 0), (0, 1, 0), 90)),
    "lower_arm": _arm_flat(p.LOWER_INNER, p.LOWER_OUTER),
    "upper_arm": _arm_flat(p.UPPER_INNER, p.UPPER_OUTER),
    "lower_arm_mirrored": lambda s: mirrored(_arm_flat(p.LOWER_INNER, p.LOWER_OUTER)(mirrored(s))),
    "upper_arm_mirrored": lambda s: mirrored(_arm_flat(p.UPPER_INNER, p.UPPER_OUTER)(mirrored(s))),
    "shock_rod": lambda s: on_bed(s.rotate((0, 0, 0), (0, 1, 0), -90)),
    "shock_spring": lambda s: on_bed(s.rotate((0, 0, 0), (1, 0, 0), 90)),
    "coupon_spring": lambda s: on_bed(s.rotate((0, 0, 0), (1, 0, 0), 90)),
    "peg_carrier": _flipped,
    "horn_adapter": _flipped,
}
_TPU = ("shock_spring", "saver_spring", "coupon_spring", "coupon_saver")
MATERIAL = {n: ("TPU", "orange") if n in _TPU else ("PETG", "charcoal") for n in PRINTED}
QTY = (
    {n: 1 for n in PRINTED}
    | {n: 2 for n in ("c_hub", "tie_rod")}
    | {n: 4 for n in ("shock_rod", "shock_tube", "shock_spring")}
)

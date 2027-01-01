"""Chassis, body and electronics trays.

Front axle parts (front_module, front_shock_deck, front_skid_plate, servo_lid, bumper) are in the front axle frame.
Rear axle parts (rear_module, rear_shock_deck, rear_skid_plate, rear_bumper_clip) are in the rear frame
(same +X forward / +Y left / +Z up orientation, origin at rear live-axle static centre x_car = -135.0).
Central parts (tub, shell, battery_strap, signal_sled, power_sled) and electronics are in the car frame.
"""
from functools import lru_cache

import cadquery as cq
import numpy as np

from . import params as p

# --- private constants -------------------------------------------------------
FAR = 200.0
DECK_Z0 = 17.0                  # front deck underside over ribs and core: puts the pivot caps flat on the print bed
DECK_Z1 = p.MODULE_TOP_Z + p.DECK_T
DECK_SCREW = (25.0, 15.5)
NOSE_X = 38.0                   # end face of the car, middle; its plan curve is concentric with the bumper
ARC_R = 104.0                   # plan radius of the bumper face
ARC_X = p.FACE_ARC_X - ARC_R
NOSE_SUM = 57.0                 # x + z of the 45 deg plane shared by the deck bevel and the nose cowl; the cabin has the same slope
CHIN = 27.9                     # x - z of the 45 deg underside of the end face
DECK_BACK_X = -43.0             # covers the wire trough, 2 mm shadow gap to the shell
COVER_Z1 = 19.0
HEAD_SINK = 1.8                 # button head depth
SLOT_R = (p.JOURNAL_D + p.JOURNAL_CLEAR) / 2

HOOP_OUT = ((21.0, 27.0), (13.8, p.HOOP_TOP_Z))     # x, z of the outer edge: legs lean in and stay slim
HOOP_IN = ((13.2, 27.0), (9.4, 53.0))   # window: 2 mm outside the spring below, clear of the tube above
HOOP_Y0 = 15.3                  # inner face, 1 mm outside the servo tabs
LUG_R = 4.8
LUG_OUT_X = 12.6                # lugs are thick enough to hide head and tip of the M3x20

LID_X = 0.5                     # centre of the servo ears
LID_SCREW_Y = 11.2
LID_SEAT_Z = 26.0
COWL_TOP = p.SERVO_CASE_Z + p.SERVO_BODY[2] + 2.2 + 1.4      # room for an MG90S

BEAM_Y, BEAM_Z = 13.5, -16.2    # notch in the rib that takes the stiffening beam of the skid
RAIL_TOP_Z = 1.9                # flush with the bumper, which is open there to slide on from below
RAIL = ((28.0, 6.0), (31.0, 10.0), (34.0, 10.0))        # x, half width of the bumper T-rail
BUMPER_Z = (-19.8, 2.0)
BUMPER_BEVEL = (4.5, 2.6)       # 45 deg, below and above: a slim edge instead of a block; the top is the print bed
BUMPER_HALF_Y = 44.0            # as wide as the body
BUMPER_WALL = 1.6

FLANGE_T = 4.0
BOTTOM_CHAMFER = 3.0
WIRE_SLOT = (9.0, -4.5, 10.5)   # half width, z0, z1
TONGUE = (-53.0, 7.0, -16.0)    # x end, half width, top; carries the lock screw (front axle frame)
LOCK_X = -49.0
PAD_X = p.TUB_HALF_X - 8.0      # inner face of the thick joint pads
FLOOR_Z = p.TUB_BOTTOM_Z + p.TUB_FLOOR
BAY_X = p.BATTERY[0] / 2 + p.BATTERY_CLEAR + p.BATTERY_WIRE     # low rib that ends the battery bay
BAY_T, BAY_H = 1.4, 9.0
CATCH_Z = FLOOR_Z + 2.0         # sled catches, just above the sled floor

NOSE_Z = 24.0                   # 45 deg nose starts here, so the shell prints without support inside
TONGUE_Y = 10.5
FINGER_X = -72.5
FINGER_W, FINGER_T, FINGER_L, FINGER_HOOK = 8.0, 1.6, 20.9, 1.5

SLED_T = 1.6
SLED_X = (BAY_X + BAY_T + .3, 71.4)     # lower wall, end
SHELF_X = 44.0                  # upper wall of the power sled: over the wires, clear of the battery
FUSE = (8.0, 28.0, 8.0)         # MEASURE, inline holder
USB_X = (45.5, 69.0)
OPEN_Z = 0.75                   # strap, switch and shell buttons sit on one line
SWITCH_X = -56.0
SWITCH_INSET = 3.1              # switch flat panel sunk 3.1 mm inside curved flank at SWITCH_X
SLAT_Z, SLAT_T, SLAT_D = (26.0, 32.0, 38.0, 44.0), 2.0, 2.4      # tail grille, printed flat on the bed
STOP_Y = tuple((a + b) / 2 for a, b in zip(p.BATTERY_CELL_Y, p.BATTERY_CELL_Y[1:]))
MOTOR_WIRE_NOTCH = (8.0, 6.0)   # width (Y), height (Z) rear motor-wire exit notch on power_sled

# --- rear module & rear shock deck private constants (rear frame) ------------
REAR_FLANGE_X0 = p.REAR_TUB_FACE_X - p.REAR_FLANGE_T    # +51.0
REAR_SHADOW_X = p.REAR_TUB_FACE_X - p.SHADOW_GAP        # +53.0 (2 mm shadow gap behind white shell)
REAR_TONGUE_X = p.REAR_TUB_FACE_X + 8.0                 # +63.0 (exact mirror of front -53.0)
REAR_LOCK_X = p.REAR_TUB_FACE_X + 4.0                   # +59.0 (exact mirror of front -49.0)
REAR_DECK_Z0, REAR_DECK_Z1 = p.REAR_BRIDGE_Z            # (33.0, 41.0)
REAR_DECK_TOP_Z = REAR_DECK_Z1 + p.DECK_T               # 45.0
REAR_PILLAR_BACK_X = -31.5                              # flush with rear prow at |Y| = 34.5
REAR_DECK_SCREW_X = (-28.0, 24.0)
REAR_DECK_SCREW_Y = sum(p.REAR_BRIDGE_Y) / 2            # 32.25
REAR_SKID_SCREW = (48.0, 32.25)
REAR_CLIP_SCREW = (-26.0, 10.0)
REAR_CLEVIS_Y0 = p.REAR_ARM_Y - p.REAR_CLEVIS_GAP / 2   # 45.8
REAR_CLEVIS_Y1 = p.REAR_ARM_Y + p.REAR_CLEVIS_GAP / 2   # 54.2
REAR_CLEVIS_SEAT_Y = REAR_CLEVIS_Y1 + p.SHOCK_LUG_T     # 59.7
REAR_CLEVIS_END_Y = REAR_CLEVIS_SEAT_Y + HEAD_SINK      # 61.5
REAR_CLEVIS_R = 6.5
REAR_CLEVIS_FLOOR_Z = -13.0                             # 9.0 mm below pivot (48, -4)
REAR_SHOCK_Y0 = p.REAR_SHOCK_UPPER[1] - p.SHOCK_LUG_GAP / 2     # 46.8
REAR_SHOCK_Y1 = p.REAR_SHOCK_UPPER[1] + p.SHOCK_LUG_GAP / 2     # 53.2
REAR_SHOCK_SEAT_Y = REAR_SHOCK_Y1 + p.SHOCK_LUG_T       # 58.7
REAR_SHOCK_END_Y = REAR_SHOCK_SEAT_Y + HEAD_SINK        # 60.5
REAR_SHOCK_LUG_R = 5.0


# --- helpers -----------------------------------------------------------------
def _box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def _yz(pts, x0, x1):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).polyline(pts).close().extrude(x1 - x0)


def _xz(pts, y0, y1):
    return cq.Workplane("XZ", origin=(0, y1, 0)).polyline(pts).close().extrude(y1 - y0)


def _xy(pts, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)


def _cx(y, z, r, x0, x1):
    return cq.Workplane("YZ", origin=(x0, 0, 0)).center(y, z).circle(r).extrude(x1 - x0)


def _cy(x, z, r, y0, y1):
    return cq.Workplane("XZ", origin=(0, y1, 0)).center(x, z).circle(r).extrude(y1 - y0)


def _cz(x, y, r, z0, z1):
    return cq.Workplane("XY", origin=(0, 0, z0)).center(x, y).circle(r).extrude(z1 - z0)


def _sym(pts):
    """Half outline (y >= 0) closed by its mirror image in Y."""
    return pts + [(-a, b) for a, b in reversed(pts)]


def _both(shape, plane="XZ"):
    return shape.union(shape.mirror(plane))


@lru_cache(None)
def _spline():
    """Natural cubic through BODY_STATIONS; returns knots, values, second derivatives."""
    s = np.array(p.BODY_STATIONS)
    x, v = s[:, 0], s[:, 1:]
    n, h = len(x), np.diff(x)
    a, b = np.eye(n), np.zeros_like(v)
    for i in range(1, n - 1):
        a[i, i - 1:i + 2] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]
        b[i] = 6 * ((v[i + 1] - v[i]) / h[i] - (v[i] - v[i - 1]) / h[i - 1])
    return x, v, np.linalg.solve(a, b)


def _station(xq):
    """Base half width, roof half width, roof z, roof radius at car x."""
    x, v, m = _spline()
    i = int(np.clip(np.searchsorted(x, xq) - 1, 0, len(x) - 2))
    h, a, b = x[i + 1] - x[i], x[i + 1] - xq, xq - x[i]
    return (m[i] * a ** 3 + m[i + 1] * b ** 3) / (6 * h) + (v[i] / h - m[i] * h / 6) * a + (v[i + 1] / h - m[i + 1] * h / 6) * b


def body_half_width(x):
    """Outer half width of the tub and of the shell base at car x."""
    return float(_station(x)[0])


SWITCH_Y = round(body_half_width(SWITCH_X) - SWITCH_INSET, 1)   # flat rocker-switch panel face (follows wider tub)


def _plan(inset, half_x, z0, z1):
    xs = np.linspace(-half_x, half_x, 21)
    top = [(float(x), body_half_width(x) - inset) for x in xs]
    low = [(x, -y) for x, y in reversed(top)]
    return (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(*top[0]).spline(top[1:], includeCurrent=True)
            .lineTo(*low[0]).spline(low[1:], includeCurrent=True).close().extrude(z1 - z0))


def _horn_space():
    ax, ay = p.SERVO_AXIS
    a = np.radians(np.linspace(135, 225, 13))
    pts = [(ax, ay)] + [(ax + 16 * float(np.cos(t)), ay + 16 * float(np.sin(t))) for t in a]
    s = _xy(pts, 6.3, 18.0).union(_cz(ax, ay, 6.25, 6.3, 18.0))
    r = p.HORN_ARM_W / 2 + .5                   # sides of the arm at full swing reach past the sector
    for t in a:
        s = s.union(_cz(ax + p.HORN_R * float(np.cos(t)), ay + p.HORN_R * float(np.sin(t)), r, 6.3, 18.0))
    return s


# --- front axle frame --------------------------------------------------------
def _prow(x0, z0, z1):
    """End face of the car: curved in plan like the bumper, bevelled 45 deg above and below."""
    hy, xm = p.RIB_HALF_Y, NOSE_X
    xc = ARC_X + ((xm - ARC_X) ** 2 - hy ** 2) ** .5
    s = (cq.Workplane("XY", origin=(0, 0, z0)).moveTo(x0, -hy).lineTo(xc, -hy).threePointArc((xm, 0), (xc, hy)).lineTo(x0, hy)
         .close().extrude(z1 - z0).edges("|Z").edges(cq.selectors.BoxSelector((xc - 1, -99, -99), (xc + 1, 99, 99)))
         .fillet(p.R_SMALL))
    return s.intersect(_xz([(0, -40), (CHIN - 40, -40), (CHIN + 14, 14), (NOSE_SUM - 14, 14), (NOSE_SUM - 40, 40), (0, 40)], -60, 60))


@lru_cache(None)
def front_module():
    zb, hy, rx0, rx1 = p.MODULE_BOTTOM_Z, p.RIB_HALF_Y, *p.RIB_X
    ch, back, wall = BOTTOM_CHAMFER, p.MODULE_BACK_X, p.TUB_WALL
    end_y = body_half_width(80.0)
    s = _box(rx0, rx1, -hy, hy, zb, DECK_Z0).union(_box(-rx1, -rx0, -hy, hy, zb, DECK_Z0))
    # Wire trough and flange towards the tub
    trough = _xy([(-rx1, -hy), (-rx1, hy), (back + FLANGE_T, end_y), (back, end_y),
                  (back, -end_y), (back + FLANGE_T, -end_y)], zb, DECK_Z0)
    iy, iz = hy - wall, zb + wall
    trough = trough.cut(_yz(_sym([(iy - 2.5, iz), (iy, iz + 2.5), (iy, 40)]), back + FLANGE_T, -rx1))
    s = s.union(trough)
    for y in (13.0, -13.0):
        s = s.union(_box(back + 1, -rx1 + 1, y - 1.2, y + 1.2, zb, -8.0))
    # Core walls, which guide the rack
    cy0, cy1 = p.CORE_WALL_Y
    wx0, wx1 = p.RACK_WINDOW_X
    wz0, wz1 = p.RACK_WINDOW_Z
    core = _box(-rx0 - 1, rx0 + 1, cy0, cy1, zb, DECK_Z0).cut(_box(wx0, wx1, 0, 40, wz0, wz1))
    core = core.cut(_box(4, 17, 0, 40, -11, 7).edges("|Y").fillet(p.R_SMALL))          # lightening and wiring
    core = core.cut(_box(LID_X - 2.5, LID_X + 2.5, 0, 14, 12.5, 30))            # tip of the lid screw
    s = s.union(_both(core)).cut(_horn_space())
    # Deck screw bosses, 45 deg underneath. In front they widen into one calm face, which also hides the pivots
    # and is the top stop of the bumper.
    boss = [(27.5, .1), (28, .1), (29.6, 1.7), (29.6, DECK_Z0), (27.5, DECK_Z0)]
    s = s.union(_prow(27.5, .1, DECK_Z0))
    for y in (DECK_SCREW[1], -DECK_SCREW[1]):
        s = s.union(_xz(boss, y - 4, y + 4).mirror("YZ"))
    # Bumper T-rail
    (x0, w0), (x1, w1), (x2, _) = RAIL
    s = s.union(_xy([(x0 - 1, -w0), (x1, -w0), (x1, -w1), (x2, -w1), (x2, w1), (x1, w1), (x1, w0), (x0 - 1, w0)],
                    zb, RAIL_TOP_Z))
    # Break the lower corners to continue the tub chamfer
    e = end_y
    s = s.intersect(_yz(_sym([(e - ch, zb), (e, zb + ch), (e, 40)]), -60, 60))
    # Tub joint: dovetails carry the load, the tongue only holds the lock screw
    neck, head = p.DOVETAIL_NECK / 2, p.DOVETAIL_NECK / 2 + p.DOVETAIL_DEPTH / 2
    for y in (p.JOINT_Y, -p.JOINT_Y):
        s = s.union(_xy([(back + 1, y - neck), (back + 1, y + neck), (back, y + neck), (back - p.DOVETAIL_DEPTH, y + head),
                         (back - p.DOVETAIL_DEPTH, y - head), (back, y - neck)], zb, p.DOVETAIL_TOP_Z))
    tx, ty, tz = TONGUE
    s = s.union(_box(tx, back + 1, -ty, ty, zb, tz).edges("|Z and <X").fillet(2))
    s = s.cut(_cz(LOCK_X, 0, p.M3_CLEAR / 2, zb - 1, tz + 1)).cut(_cz(LOCK_X, 0, p.M3_CBORE_D / 2, zb - 1, zb + HEAD_SINK))
    wy, wz0, wz1 = WIRE_SLOT
    s = s.cut(_box(back - 1, back + FLANGE_T + 1, -wy, wy, wz0, wz1).edges("|X").fillet(p.R_SMALL))
    # Captive pivot slots
    (ly, lz), (uy, uz) = p.LOWER_INNER, p.UPPER_INNER
    for sy in (1, -1):
        for a, b in ((rx0 - .01, rx1), (-rx1 - .01, -rx0 + .01)):
            s = s.cut(_cx(sy * ly, lz, SLOT_R, a, b)).cut(_box(a, b, sy * ly - SLOT_R, sy * ly + SLOT_R, zb - 1, lz))
            s = s.cut(_cx(sy * uy, uz, SLOT_R, a, b)).cut(_box(a, b, sy * uy - SLOT_R, sy * uy + SLOT_R, uz, 40))
        s = s.cut(_cx(sy * 19.0, 1.0, 4.0, -rx1 - 1, -rx0 + 1))                 # wiring passage into the trough
    s = s.cut(_box(-rx1 - 1, -rx0 + 1, -9, 9, -4, 8).edges("|X").chamfer(3))    # wiring and weight
    # Skid beams and screws, deck screws
    for sx in (1, -1):
        s = s.cut(_box(min(sx * rx0, sx * rx1), max(sx * rx0, sx * rx1), -BEAM_Y, BEAM_Y, zb - 1, BEAM_Z))
        s = s.cut(_cz(sx * 25.0, 0, p.M3_PILOT / 2, zb, -7.0))
        for y in (DECK_SCREW[1], -DECK_SCREW[1]):
            s = s.cut(_cz(sx * DECK_SCREW[0], y, p.M3_PILOT / 2, 8.5, 40))
    return s


@lru_cache(None)
def _hoop():
    """One front side hoop, +Y: a slim arch seen from the side, cut to a leaning strip seen from the front."""
    z0, z1 = DECK_Z1 - 1, p.HOOP_TOP_Z

    def arch(line, bottom, r):
        (xa, za), (xb, zb) = line
        return (cq.Workplane("XZ", origin=(0, 60, 0)).polyline([(-xa, bottom), (-xa, za), (-xb, zb), (xb, zb), (xa, za), (xa, bottom)])
                .close().extrude(60).edges("|Y and >Z").fillet(r))
    strip = _yz([(HOOP_Y0, z0), (p.DECK_EDGE_Y, z0), (p.DECK_EDGE_Y, 30), (25.5, 50), (25.5, z1), (HOOP_Y0, z1)],
                -30, 30).edges("|X and >Z").fillet(p.R_SMALL)
    hoop = arch(HOOP_OUT, z0, p.R_LARGE).cut(arch(HOOP_IN, z0 - 1, p.R_LARGE)).intersect(strip)
    # Round the long outer edges. 2 mm, not R_SMALL: more would cost too much of the bending section
    (xa, za), (xb, zb) = HOOP_OUT

    def outline(e):
        c = e.Center()
        return c.z > zb - 5 or c.z > za + 1 and abs(abs(c.x) - xa - (xb - xa) * (c.z - za) / (zb - za)) < 1.5
    long = [e for e in hoop.edges().vals() if outline(e) and (e.BoundingBox().zmax - e.BoundingBox().zmin > .1 or
                                                              e.BoundingBox().ymax - e.BoundingBox().ymin < .1)]
    hoop = hoop.newObject(long).fillet(2)
    # Lugs, thickened outwards into 45 deg gussets which hide the screw
    y, z = p.SHOCK_UPPER
    g = p.SHOCK_LUG_GAP / 2
    lug = _cx(y, z, LUG_R, g, LUG_OUT_X).union(_box(g, LUG_OUT_X, 24, y, z - LUG_R + .8, z + LUG_R))
    k = LUG_R / 2 ** .5
    gus = _yz([(y + k, z - k), (y, z), (24, z), (24, z - 2 * k - (y - 24))], 8.2, LUG_OUT_X)
    lug = lug.union(gus).faces(">X").chamfer(1.4)
    return hoop.union(_both(lug, "YZ"))


@lru_cache(None)
def front_shock_deck():
    rx0, rx1 = p.RIB_X
    hy, cy = p.RIB_HALF_Y, p.CORE_WALL_Y[1]
    back = -30.0
    s = _box(back, rx1, -cy, cy, DECK_Z0, DECK_Z1)
    s = s.union(_box(back, -rx0, -hy, hy, DECK_Z0, DECK_Z1).edges("|Z and <X").fillet(p.R_SMALL))
    s = s.union(_box(-rx1, rx1, -p.DECK_EDGE_Y, p.DECK_EDGE_Y, p.MODULE_TOP_Z, DECK_Z1)
                .cut(_both(_box(-HOOP_IN[0][0], HOOP_IN[0][0], 17, 40, 0, 40).edges("|Z and <Y").fillet(p.R_LARGE / 2))))
    s = s.union(_prow(rx0, DECK_Z0, DECK_Z1))
    s = s.faces(">Z").chamfer(p.EDGE)
    # Cover over the wire trough
    e = body_half_width(80.0) - .2
    s = s.union(_xy([(-25.0, -hy), (-25.0, hy), (DECK_BACK_X, e), (DECK_BACK_X, -e)], DECK_Z0, COVER_Z1)
                .faces(">Z").edges("<X").chamfer(p.EDGE))
    s = s.union(_both(_hoop()))
    # Servo: case, ears, horn arm
    bx0, bx1 = p.SERVO_BODY_X
    c, w = p.SERVO_CLEAR, p.SERVO_BODY[1] / 2 + p.SERVO_CLEAR
    mid = (bx0 + bx1) / 2
    ear = p.SERVO_EAR_SPAN / 2 + c
    s = s.cut(_box(bx0 - c, bx1 + c, -w, w, 0, 40)).cut(_box(mid - ear, mid + ear, -w, w, p.SERVO_EAR_Z, 40))
    s = s.cut(_box(-21.8, bx0, -p.HORN_SLOT_W / 2, p.HORN_SLOT_W / 2, 0, 40)).cut(_horn_space())
    s = s.cut(_box(-39.5, -33.0, -7, 7, 0, 40).edges("|Z").fillet(p.R_SMALL))           # servo plug
    for sy in (1, -1):
        s = s.cut(_cz(LID_X, sy * LID_SCREW_Y, p.M3_PILOT / 2, 0, 40))
        for sx in (1, -1):
            x, y = sx * DECK_SCREW[0], sy * DECK_SCREW[1]
            s = s.cut(_cz(x, y, p.M3_CLEAR / 2, 0, 40)).cut(_cz(x, y, p.M3_CBORE_D / 2, DECK_Z1 - HEAD_SINK, 60))
        uy, uz = p.UPPER_INNER
        s = s.cut(_cx(sy * uy, uz, SLOT_R, rx0, rx1 + .05)).cut(_cx(sy * uy, uz, SLOT_R, -rx1 - .05, -rx0))
        # Shock screws: heads on the -X side of both hoops, facing the cabin
        y, z = p.SHOCK_UPPER
        lug = p.SHOCK_LUG_GAP / 2
        s = s.cut(_cx(sy * y, z, p.M3_CLEAR / 2, -20, 0)).cut(_cx(sy * y, z, p.M3_PILOT / 2, 0, 11.6))
        s = s.cut(_cx(sy * y, z, p.M3_CBORE_D / 2, -40, -lug - p.SHOCK_LUG_T))
    return s


@lru_cache(None)
def front_skid_plate():
    z1 = p.MODULE_BOTTOM_Z
    z0 = z1 - p.SKID_T
    rx0, rx1 = p.RIB_X
    hy = p.RIB_HALF_Y - 2.5
    s = _box(-rx0 - 1, rx0 + 1, -15, 15, z0, z1)
    s = s.union(_box(rx0, 32, -hy, hy, z0, z1)).union(_box(28, 36, -16, 16, z0, z1)).union(_box(-31, -rx0, -hy, hy, z0, z1))
    s = s.edges("|Z").edges(">X or <X or >Y or <Y").fillet(p.R_SMALL).faces("<Z").chamfer(1.4)
    for sx in (1, -1):
        a, b = sorted((sx * (rx0 + .2), sx * (rx1 - .2)))
        s = s.union(_box(a, b, -BEAM_Y + .2, BEAM_Y - .2, z1 - .5, BEAM_Z - .2))
        for sy in (1, -1):
            y, z = sy * p.LOWER_INNER[0], p.LOWER_INNER[1]
            s = s.union(_box(a, b, y - 3.85, y + 3.85, z1 - .5, z - 1.5))
            s = s.cut(_cx(y, z, SLOT_R, min(sx * rx0, sx * rx1) - .1, max(sx * rx0, sx * rx1) + .1))
        s = s.cut(_cz(sx * 25, 0, p.M3_CLEAR / 2, z0 - 1, 0)).cut(_cz(sx * 25, 0, p.M3_CBORE_D / 2, z0 - 1, z0 + HEAD_SINK))
    return s


# Aliases preserving RC-car names for front axle parts
axle_module = front_module
shock_deck = front_shock_deck
skid_plate = front_skid_plate


def _lid_screws(s):
    for y in (LID_SCREW_Y, -LID_SCREW_Y):
        s = s.cut(_cz(LID_X, y, p.M3_CLEAR / 2, 0, 60)).cut(_cz(LID_X, y, p.M3_CBORE_D / 2, LID_SEAT_Z, 60))
    return s


COWL_Y, COWL_WALL = 7.9, 1.5            # half width between the lid screws
COWL_HUMP = (6.6, 14.2, 12.0, COWL_TOP)
COWL_NOSE = (22.4, 28.0, 25.0, 33.6)


def _cowl_body(d):
    """Spine, hump and nose of the cowl, inset by d and then open below. They share one 45 deg front face."""
    k = 2 ** .5 * d
    ez, front = p.SERVO_EAR_Z + p.SERVO_EAR_T, NOSE_SUM + .2 - k
    low, xe, xb = DECK_Z1 + .1, LID_X - 19.5 + d, LID_X - 13.4 + d
    back = ez + 3.2 - LID_X + 19.5 - k      # z - x of the slope behind the servo
    if d:
        low, ez = low - 1, ez - 1
    out = [_xz([(xe, ez), (xe, xe + back), (xb, xb + back), (xb, COWL_TOP - d), (COWL_HUMP[0] + 2, COWL_TOP - d), (COWL_HUMP[0] + 2, ez)],
               -COWL_Y + d, COWL_Y - d)]
    face = _xz([(0, low), (front - low, low), (front - 45, 45), (0, 45)], -40, 40)
    for (x, w0, w1, zt), z0 in ((COWL_HUMP, ez), (COWL_NOSE, low)):
        q = _yz(_sym([(w0 - d, z0), (w1 - d, zt - d)]), x + d, 40).edges("|X and >Z").fillet(max(p.R_SMALL - d, 1.0))
        out.append(q.intersect(face))
    return out


@lru_cache(None)
def servo_lid():
    """Front only: the white nose. Clamps the servo ears and hides the servo and two deck screws. Hollow, open below."""
    x, c, ez = LID_X, p.SERVO_CLEAR, p.SERVO_EAR_Z + p.SERVO_EAR_T
    spine, hump, nose = _cowl_body(0)
    s = spine.union(hump).union(nose)
    s = s.faces(cq.selectors.NearestToPointSelector((NOSE_SUM - 27, 0, 27))).edges("not(|Y and <Z)").chamfer(p.EDGE)
    i, h, n = _cowl_body(COWL_WALL)
    i = i.union(h)
    # Two cross walls press on the ears
    hx = p.SERVO_BODY[0] / 2 + c
    for a, b in ((hx, hx + 2.0), (-hx - 2.0, -hx)):
        i = i.cut(_box(x + a, x + b, -20, 20, ez, 60))
    s = s.cut(i).cut(n)
    # Screw tabs in the windows of the hoops
    ty, tz, yi = 14.5, ez + 3.2, COWL_Y - .7
    tab = _yz(_sym([(ty, DECK_Z1 + .4), (ty, tz), (yi, tz + ty - yi)]), x - 5.5, x + 6.5)
    s = s.union(tab.edges("|Z and <X").fillet(2).cut(_box(-30, 30, -yi, yi, 0, 60)))
    y = p.SERVO_BODY[1] / 2 + c + .2
    s = s.cut(_box(x - 17.5, x + 17.5, -y, y, 0, ez))
    s = s.cut(_box(-40, x - hx + 1, -3.5, 3.5, ez + 5, ez + 10))            # servo wire, towards the cabin only
    return _lid_screws(s)


@lru_cache(None)
def bumper():
    """Black TPU crush-cell bumper; used front (as-is) and rear (rotated 180 deg about Z)."""
    x0, x1 = p.BUMPER_X
    z0, z1 = BUMPER_Z
    hy, t = BUMPER_HALF_Y, BUMPER_WALL

    def plan(d):
        """Outline inset by d in front and at the ends; the back stays flat against the ribs."""
        e, rad = hy - d, ARC_R - d
        xc = x1 - ARC_R + (rad * rad - e * e) ** .5
        o = (cq.Workplane("XY").moveTo(x0, -e).lineTo(xc, -e).threePointArc((x1 - d, 0), (xc, e)).lineTo(x0, e).close().extrude(1)
             .edges("|Z").edges(cq.selectors.BoxSelector((xc - .1, -99, -9), (xc + .1, 99, 9))).fillet(max(p.R_LARGE - d, 1.0)))
        return o.faces("<Z").wires().val()

    def body(levels):
        """Ruled solid through (inset, height) levels."""
        out = None
        for (d0, za), (d1, zb) in zip(levels, levels[1:]):
            q = cq.Workplane(obj=cq.Solid.makeLoft([plan(d).translate(cq.Vector(0, 0, z)) for d, z in ((d0, za), (d1, zb))], True))
            out = q if out is None else out.union(q)
        return out
    (e, f), k = BUMPER_BEVEL, 2 ** .5 * t
    s = body([(e, z0), (0, z0 + e), (0, z1 - f), (f, z1)])
    s = s.intersect(_xz([(x0, z0), (x0, x0 - CHIN - .3), (60, 60 - CHIN - .3), (60, z0)], -60, 60))        # under the end face
    c = p.FIT_SLIDE
    (_, w0), (r1, w1), (r2, _) = RAIL
    # Crush cells, open below
    cells = body([(e + k + 1, z0 - 1), (t, z0 + e + k - t), (t, z1 - f - k + t), (max(f + k - 2, t + .01), z1 - 2)]).intersect(
        _box(x0 + t, 99, -99, 99, -99, 99))
    cells = cells.cut(_box(0, r2 + c + t, -w1 - c - t, w1 + c + t, z0 - 2, z1))
    for y in (0, 15, 30):
        for sy in ((1, -1) if y else (1,)):
            cells = cells.cut(_box(0, 60, sy * y - .8, sy * y + .8, z0 - 2, z1))
    s = s.cut(cells)
    rail = _box(0, r1 + 1, -w0 - c, w0 + c, z0 - 1, z1 + 1).union(
        _box(r1 - c, r2 + c, -w1 - c, w1 + c, z0 - 1, z1 + 1))
    return s.cut(rail)


# --- rear axle frame ---------------------------------------------------------
@lru_cache(None)
def rear_module():
    """Live-axle rear chassis module (rear frame, +X forward toward tub).

    Prints flat on z = -20.0 mm without supports: front flange & dovetails meet tub at x = +55.0,
    outboard trailing-arm clevises sit at (48.0, +-50.0, -4.0), twin overhead spars at
    |Y| = [29.0, 35.5], Z = [33.0, 41.0] leave |Y| < 29 open for the swinging rear gearbox pod,
    and rear prow bulkhead + T-rail carry the reused bumper at x = [-55.0, -28.3].
    """
    zb = p.MODULE_BOTTOM_Z
    ch = BOTTOM_CHAMFER
    end_y = body_half_width(-80.0)
    by0, by1 = p.REAR_BRIDGE_Y
    bz0, bz1 = p.REAR_BRIDGE_Z
    fx0, fx1 = REAR_FLANGE_X0, p.REAR_TUB_FACE_X

    # 1. Front bulkhead flange meeting tub at x = +55.0 (bottom chamfer matches tub)
    front = _box(fx0, fx1, -end_y, end_y, zb, p.TUB_TOP_Z)
    front = front.intersect(_yz(_sym([(end_y - ch, zb), (end_y, zb + ch), (end_y, 40)]), fx0 - 1, fx1 + 1))

    # 2. Twin overhead bridge spars + front/rear pillars with 45-deg corbels (|Y| in [29.0, 35.5])
    #    Clears the 18 mm live-axle tube across droop (-7.45) to solid (+17.8) and stays behind x = 53 above z = 18.
    spar_pts = [
        (REAR_PILLAR_BACK_X, 3.6), (REAR_PILLAR_BACK_X, bz1), (REAR_SHADOW_X, bz1),
        (REAR_SHADOW_X, zb), (41.5, zb), (41.5, 11.5), (20.0, bz0),
        (-10.0, bz0), (-24.0, 19.0), (-24.0, zb), (-28.0, zb), (-28.0, 0.1),
    ]
    spar = _xz(spar_pts, by0, by1)
    # Break the lower outer corner of the side spars to continue the tub chamfer
    spar = spar.intersect(_yz([(by0 - 1, zb), (by1 - ch, zb), (by1, zb + ch), (by1, 50), (by0 - 1, 50)], -40, 60))
    s = front.union(_both(spar))

    # 3. Rear prow bulkhead + bumper T-rail (exact mirror of front prow & T-rail)
    prow_bulk = _yz([(-by1, 0.1), (-by1 + ch, zb), (by1 - ch, zb), (by1, 0.1), (by1, 17.0), (-by1, 17.0)], -28.0, -24.0)
    # Step forward face back to REAR_PROW_X[1] = -26.5 above z = +2.0 so full-droop pod stays clear
    prow_bulk = prow_bulk.cut(_xz([(-26.5, 4.5), (-24.0, 2.0), (-22.0, 2.0), (-22.0, 25.0), (-26.5, 25.0)], -by0, by0))
    # Local bosses on lower bulkhead for the two rear_bumper_clip M3x12 screws
    _, cy = REAR_CLIP_SCREW
    clip_boss = _xz([(-28.0, zb), (-22.5, zb), (-22.5, -5.0), (-24.0, -3.5), (-28.0, -3.5)], cy - 4.0, cy + 4.0)
    s = s.union(prow_bulk).union(_both(clip_boss))
    s = s.union(_prow(27.5, .1, DECK_Z0).mirror("YZ"))
    # Reused bumper T-rail, mirrored to -X
    (x0, w0), (x1, w1), (x2, _) = RAIL
    s = s.union(_xy([(-x0 + 1, -w0), (-x1, -w0), (-x1, -w1), (-x2, -w1), (-x2, w1), (-x1, w1), (-x1, w0), (-x0 + 1, w0)],
                    zb, RAIL_TOP_Z))

    # 4. Outboard trailing-arm clevises at REAR_PIVOT_XZ = (48.0, -4.0), |Y| = 50.0, gap 8.4 mm
    px, pz = p.REAR_PIVOT_XZ
    cr = REAR_CLEVIS_R
    # Bottom outrigger bridge connecting bulkhead to outer ear (9.0 mm clear below pivot axis)
    outrigger = _box(px - cr, px + cr, by1 - 2.0, REAR_CLEVIS_END_Y, zb, REAR_CLEVIS_FLOOR_Z)
    # Inner ear (|Y| = 33.5..45.8) and outer ear (|Y| = 54.2..61.5), rounded at top around pivot axis
    inner_ear = _box(px - cr, px + cr, by1 - 2.0, REAR_CLEVIS_Y0, zb, pz).union(
        _cy(px, pz, cr, by1 - 2.0, REAR_CLEVIS_Y0))
    # Tie inner ear cleanly into the front flange up to z = +8.0
    inner_ear = inner_ear.union(_box(fx0, px + cr, by1 - 2.0, REAR_CLEVIS_Y0, zb, pz + cr))
    outer_ear = _box(px - cr, px + cr, REAR_CLEVIS_Y1, REAR_CLEVIS_END_Y, zb, pz).union(
        _cy(px, pz, cr, REAR_CLEVIS_Y1, REAR_CLEVIS_END_Y))
    clevis = outrigger.union(inner_ear).union(outer_ear)
    # Keep clevis strictly behind x = 54.8 so it clears the tub at x = 55.3
    clevis = clevis.intersect(_box(px - cr - 1, p.REAR_TUB_FACE_X - .2, 0, REAR_CLEVIS_END_Y + 1, zb - 1, 20))
    s = s.union(_both(clevis))

    # 5. Tub joint: exact mirror of front_module dovetails + lock tongue at x = +55.0
    neck, head = p.DOVETAIL_NECK / 2, p.DOVETAIL_NECK / 2 + p.DOVETAIL_DEPTH / 2
    for y in (p.JOINT_Y, -p.JOINT_Y):
        s = s.union(_xy([(fx1 - 1, y - neck), (fx1 - 1, y + neck), (fx1, y + neck),
                         (fx1 + p.DOVETAIL_DEPTH, y + head), (fx1 + p.DOVETAIL_DEPTH, y - head), (fx1, y - neck)],
                        zb, p.DOVETAIL_TOP_Z))
    _, ty, tz = TONGUE
    s = s.union(_box(fx1 - 1, REAR_TONGUE_X, -ty, ty, zb, tz).edges("|Z and >X").fillet(2))
    s = s.cut(_cz(REAR_LOCK_X, 0, p.M3_CLEAR / 2, zb - 1, tz + 1)).cut(
        _cz(REAR_LOCK_X, 0, p.M3_CBORE_D / 2, zb - 1, zb + HEAD_SINK))

    # 6. Wire passage for the rear N20 motor cable (aligned with tub rear wire slot)
    wy, wz0, wz1 = WIRE_SLOT
    s = s.cut(_box(fx0 - 1, fx1 + 1, -wy, wy, wz0, wz1).edges("|X").fillet(p.R_SMALL))

    # 7. Fastener holes
    for sy in (1, -1):
        # Trailing-arm pivot M3x20 (horizontal along Y, head counterbored outboard)
        y_cb0, y_cb1 = sorted((sy * REAR_CLEVIS_SEAT_Y, sy * (REAR_CLEVIS_END_Y + 5)))
        y_cl0, y_cl1 = sorted((sy * (REAR_CLEVIS_Y1 - 1), sy * (REAR_CLEVIS_END_Y + 1)))
        y_pi0, y_pi1 = sorted((sy * (by1 + 2.5), sy * (REAR_CLEVIS_Y0 + 1)))
        s = s.cut(_cy(px, pz, p.M3_CBORE_D / 2, y_cb0, y_cb1))
        s = s.cut(_cy(px, pz, p.M3_CLEAR / 2, y_cl0, y_cl1))
        s = s.cut(_cy(px, pz, p.M3_PILOT / 2, y_pi0, y_pi1))
        # Deck mounting M3x12 pilot holes (4x)
        for dx in REAR_DECK_SCREW_X:
            s = s.cut(_cz(dx, sy * REAR_DECK_SCREW_Y, p.M3_PILOT / 2, 30.0, bz1 + 1))
        # Rear skid plate M3x12 pilot holes (2x)
        s = s.cut(_cz(REAR_SKID_SCREW[0], sy * REAR_SKID_SCREW[1], p.M3_PILOT / 2, zb - 1, -7.0))
        # Rear bumper clip M3x12 pilot holes (2x)
        s = s.cut(_cz(REAR_CLIP_SCREW[0], sy * REAR_CLIP_SCREW[1], p.M3_PILOT / 2, zb - 1, -7.0))
    return s


@lru_cache(None)
def _rear_hoop():
    """One rear shock hoop (+Y): open A-frame rising to REAR_HOOP_TOP_Z with Y-axis clevis at REAR_SHOCK_UPPER.

    Prints flat on z = 41.0 without supports: forward 45-deg clevis wing stays clear of the tilted
    shock tube, while an aft top bridge ties the outer lug back into the main hoop in double shear.
    """
    z0, z1 = REAR_DECK_Z1, REAR_DECK_TOP_Z
    zt = p.REAR_HOOP_TOP_Z
    by0, by1 = p.REAR_BRIDGE_Y
    ux, uy, uz = p.REAR_SHOCK_UPPER
    lr = REAR_SHOCK_LUG_R

    # Inner hoop arch in XZ, clipped to a gently leaning Y strip that clears the shock tube (Y >= 42 below z = 56)
    # Front edge stays at x <= 55.0 (REAR_TUB_FACE_X) so tub (x_rear >= 55.3) drops straight down cleanly.
    arch_out = _xz([(29.0, z0), (29.0, z1), (42.0, zt), (55.0, zt), (55.0, 58.0), (REAR_SHADOW_X, z1), (REAR_SHADOW_X, z0)],
                   0.0, 60.0).edges("|Y and >Z").fillet(p.R_SMALL)
    arch_in = _xz([(36.0, z1 + 1.5), (41.0, 58.0), (49.0, 58.0), (49.0, z1 + 1.5)],
                  0.0, 60.0).edges("|Y").fillet(p.R_SMALL)
    strip = _yz([(by0, z0), (by1, z0), (by1, z1), (41.5, 60.0), (REAR_SHOCK_Y0, 65.3),
                 (REAR_SHOCK_Y0, zt), (38.5, zt), (38.5, 64.5), (by0, z1)], 20.0, 62.0)
    hoop = arch_out.cut(arch_in).intersect(strip)

    # Inner clevis lug (|Y| = 38.5..46.8) and outer clevis lug (|Y| = 53.2..60.5)
    inner_lug = _cy(ux, uz, lr, 38.5, REAR_SHOCK_Y0)
    outer_lug = _cy(ux, uz, lr, REAR_SHOCK_Y1, REAR_SHOCK_END_Y)

    # Forward 45-deg wing at x = 56.0..59.6 (forward of shock eye & tube): grows from bed z = 41.0 at 45 deg
    wing_y0, wing_y1 = 42.0, 44.0
    wing_pts = [(wing_y0, z0), (wing_y1, z0), (REAR_SHOCK_END_Y, z0 + REAR_SHOCK_END_Y - wing_y1),
                (REAR_SHOCK_END_Y, uz + lr), (REAR_SHOCK_Y1, uz + lr), (REAR_SHOCK_Y1, uz - lr),
                (wing_y0, z0 + 14.0)]
    wing = _yz(wing_pts, 56.0, 59.6)
    # Tie wing base cleanly to side rail at z = 41.0..45.0 (convex outline, clear of shock tube & wider tub/shell)
    wing_root = _xy([(50.0, by0), (REAR_SHADOW_X, by0), (REAR_SHADOW_X, wing_y0),
                     (59.6, wing_y0), (59.6, wing_y1), (53.0, wing_y1), (50.0, by1)], z0, z1)
    # Connect forward wing into outer lug and inner hoop above z = 59.5 (Y >= 41.0 clears wider tub drop-in at x_car = -75)
    fwd_bridge = _box(ux, 59.6, REAR_SHOCK_Y1, REAR_SHOCK_END_Y, uz - lr, uz + lr)
    inner_tie = _box(52.0, 59.6, 41.0, REAR_SHOCK_Y0, uz - lr, uz + lr).intersect(
        _yz([(41.0, 55.0), (REAR_SHOCK_Y0, 55.0), (REAR_SHOCK_Y0, zt), (41.0, zt)], 50.0, 62.0))

    # Aft top bridge tying outer lug back into inner hoop smoothly (chamfered crown matching front hoop style)
    aft_bridge = _box(42.0, ux - lr - .2, 38.5, REAR_SHOCK_END_Y, uz, zt).union(
        _box(42.0, ux, REAR_SHOCK_Y1, REAR_SHOCK_END_Y, uz, uz + lr))

    part = hoop.union(inner_lug).union(outer_lug).union(wing).union(wing_root).union(fwd_bridge).union(inner_tie).union(aft_bridge)
    # Soften the upper outer crown edges so the rear hoops echo the clean front hoop finish
    part = part.intersect(
        _yz([(0.0, 0.0), (REAR_SHOCK_END_Y, 0.0), (REAR_SHOCK_END_Y, zt - 2.0),
             (REAR_SHOCK_END_Y - 2.0, zt), (0.0, zt)], 25.0, 65.0)
    )
    part = part.intersect(
        _xz([(25.0, 0.0), (62.0, 0.0), (62.0, zt - 3.5), (56.0, zt), (42.0, zt), (25.0, zt - 10.0)], 0.0, 65.0)
    )
    # Keep clevis slot (|Y| = 46.8..53.2) completely clear around the shock eye and down-aft shock path
    eye_slot = _cy(ux, uz, lr + .4, REAR_SHOCK_Y0, REAR_SHOCK_Y1).union(
        _box(ux - 10.0, ux + lr + .4, REAR_SHOCK_Y0, REAR_SHOCK_Y1, z0 - 1, uz))
    return part.cut(eye_slot)


@lru_cache(None)
def rear_shock_deck():
    """Bolts onto rear_module at z = +41.0; carries open rear shock hoops to REAR_HOOP_TOP_Z = 70.0."""
    z0, z1 = REAR_DECK_Z1, REAR_DECK_TOP_Z
    by0, by1 = p.REAR_BRIDGE_Y
    ux, uy, uz = p.REAR_SHOCK_UPPER

    # Twin base rails sitting flat on rear_module spars + aft crossbar strictly inside REAR_PROW_X
    rails = _both(_box(REAR_PILLAR_BACK_X, REAR_SHADOW_X, by0, by1, z0, z1))
    cross = _box(REAR_PILLAR_BACK_X, p.REAR_PROW_X[1], -by1, by1, z0, z1)
    s = rails.union(cross).faces(">Z").chamfer(p.EDGE)
    s = s.union(_both(_rear_hoop()))

    for sy in (1, -1):
        # 4x M3x12 vertical deck screws
        for dx in REAR_DECK_SCREW_X:
            s = s.cut(_cz(dx, sy * REAR_DECK_SCREW_Y, p.M3_CLEAR / 2, z0 - 1, z1 + 1))
            s = s.cut(_cz(dx, sy * REAR_DECK_SCREW_Y, p.M3_CBORE_D / 2, z1 - HEAD_SINK, z1 + 20))
        # 2x M3x20 horizontal Y-axis upper shock screws (head counterbored outboard)
        y_cb0, y_cb1 = sorted((sy * REAR_SHOCK_SEAT_Y, sy * (REAR_SHOCK_END_Y + 5)))
        y_cl0, y_cl1 = sorted((sy * (REAR_SHOCK_Y1 - 1), sy * (REAR_SHOCK_END_Y + 1)))
        y_pi0, y_pi1 = sorted((sy * 38.0, sy * (REAR_SHOCK_Y0 + 1)))
        s = s.cut(_cy(ux, uz, p.M3_CBORE_D / 2, y_cb0, y_cb1))
        s = s.cut(_cy(ux, uz, p.M3_CLEAR / 2, y_cl0, y_cl1))
        s = s.cut(_cy(ux, uz, p.M3_PILOT / 2, y_pi0, y_pi1))
    return s


@lru_cache(None)
def rear_skid_plate():
    """Protects rear_module front bulkhead and trailing-arm clevis base; leaves live-axle bay open."""
    z1 = p.MODULE_BOTTOM_Z
    z0 = z1 - p.SKID_T
    px, _ = p.REAR_PIVOT_XZ
    s = _box(px - REAR_CLEVIS_R, p.REAR_TUB_FACE_X - .2, -44.0, 44.0, z0, z1)
    s = s.edges("|Z").fillet(p.R_SMALL).faces("<Z").chamfer(1.4)
    for sy in (1, -1):
        x, y = REAR_SKID_SCREW[0], sy * REAR_SKID_SCREW[1]
        s = s.cut(_cz(x, y, p.M3_CLEAR / 2, z0 - 1, z1 + 1))
        s = s.cut(_cz(x, y, p.M3_CBORE_D / 2, z0 - 1, z0 + HEAD_SINK))
    return s


@lru_cache(None)
def rear_bumper_clip():
    """Bolts under rear_module rear bulkhead to lock the reused TPU rear bumper onto the T-rail."""
    z1 = p.MODULE_BOTTOM_Z
    z0 = z1 - p.SKID_T
    s = _box(-36.0, -23.0, -16.0, 16.0, z0, z1)
    s = s.edges("|Z").fillet(p.R_SMALL).faces("<Z").chamfer(1.4)
    for sy in (1, -1):
        x, y = REAR_CLIP_SCREW[0], sy * REAR_CLIP_SCREW[1]
        s = s.cut(_cz(x, y, p.M3_CLEAR / 2, z0 - 1, z1 + 1))
        s = s.cut(_cz(x, y, p.M3_CBORE_D / 2, z0 - 1, z0 + HEAD_SINK))
    return s


# --- car frame ---------------------------------------------------------------
def _finger_frame(s, side):
    """Local x along the body side, y outboard, origin on the outer surface at FINGER_X; moved to the car."""
    slope = (body_half_width(FINGER_X + 1) - body_half_width(FINGER_X - 1)) / 2
    s = s.rotate((0, 0, 0), (0, 0, 1), float(np.degrees(np.arctan(slope)))).translate((FINGER_X, body_half_width(FINGER_X), 0))
    return s if side > 0 else s.mirror("XZ")


FINGER_Y1 = -p.TUB_WALL - .3                    # outer face of the finger, local
HOOK_Z = p.SHELL_BASE_Z - FINGER_L              # tip of the finger


@lru_cache(None)
def tub():
    hx, z0, z1, w = p.TUB_HALF_X, p.TUB_BOTTOM_Z, p.TUB_TOP_Z, p.TUB_WALL

    def skin(d, h):
        """Outer body with its lower edge chamfer, inset by d at the sides, full length h either way."""
        c = BOTTOM_CHAMFER
        return _loft_plan([(c + d, z0), (d, z0 + c)], h).union(_plan(d, h, z0 + c, z1))
    s = skin(0, hx)
    ihx = hx - w
    ic = 1.7                                    # inner corner, clears the battery holder
    inner = _loft_plan([(w + ic, FLOOR_Z), (w, FLOOR_Z + ic)], ihx).union(_plan(w, ihx, FLOOR_Z + ic, 40))
    # Recessed rim: carries the shell and makes the shadow line
    s = s.union(_plan(.8, hx - .8, z1 - .5, p.SHELL_BASE_Z)).cut(inner)
    solid = skin(1.0, hx)                       # keeps added features inside the skin
    joint = _both(_box(PAD_X, hx, p.JOINT_Y - 9, p.JOINT_Y + 9, FLOOR_Z - .5, 15.0))
    joint = joint.union(_box(PAD_X, hx, -8.7, 8.7, FLOOR_Z - .5, WIRE_SLOT[1] - .8))
    # Low rib at the end of the battery bay, with stops between the cells: tabs and wires stay free
    x0, x1, cz = BAY_X, BAY_X + BAY_T, CATCH_Z
    joint = joint.union(_box(x0, x1, -60, 60, FLOOR_Z - .5, FLOOR_Z + BAY_H))
    x_stop = p.BATTERY[0] / 2 + p.BATTERY_CLEAR + .2
    for y in STOP_Y:
        joint = joint.union(_xz([(x0 + .2, FLOOR_Z - .5), (x_stop, FLOOR_Z - .5), (x_stop, FLOOR_Z + 6),
                                 (x0 + .2, FLOOR_Z + BAY_H)], y - 1.2, y + 1.2))
    for y in (-26, 26):                         # click over the sled floor
        joint = joint.union(_xz([(x1 - .1, cz), (x1 + 1.1, cz), (x1 + 1.1, cz + .6), (x1 - .1, cz + 1.8)], y - 5, y + 5))
    lip = _xz([(PAD_X + .5, cz), (PAD_X - 1, cz), (PAD_X - 1, cz + .6), (PAD_X + .5, cz + 2.1)], p.JOINT_Y - 6, p.JOINT_Y + 6)
    joint = joint.union(_both(lip)).intersect(solid)
    s = s.union(joint).union(joint.rotate((0, 0, 0), (0, 0, 1), 180))
    # Strap anchors (parameterized from mid-tub half-width so wider battery bays stay flush)
    w0 = body_half_width(0.0)
    pad = _box(-12, 12, w0 - 3.8, w0 - 1.0, FLOOR_Z - .5, 10).union(
        _yz([(w0 - 3.8, 10), (w0 - 1.0, 12.8), (w0 - 1.0, 10)], -12, 12))
    s = s.union(_both(pad).intersect(solid))
    s = s.cut(_both(_box(-8.3, 8.3, w0 - 1.9, w0 + 6.0, OPEN_Z - 5.75, OPEN_Z + 5.75).edges("|Y").fillet(p.R_SMALL)))
    s = s.cut(_both(_opening(0, 16.6, 11.5))).cut(_both(_box(-8, 8, w0 - 14.0, w0 + 6.0, .8, 5.5)))
    # Module joints (symmetric at x_car = +-80.0; both front_module and rear_module mate identically)
    nk, hd, c = p.DOVETAIL_NECK / 2, p.DOVETAIL_NECK / 2 + p.DOVETAIL_DEPTH / 2, .2
    cut = None
    for y in (p.JOINT_Y, -p.JOINT_Y):
        xd = 80 - p.DOVETAIL_DEPTH - .3
        g = _xy([(80.5, y - nk - c), (80.5, y + nk + c), (80, y + nk + c), (xd, y + hd + c + .1), (xd, y - hd - c - .1),
                 (80, y - nk - c)], z0 - 1, p.DOVETAIL_TOP_Z + .1)
        cut = g if cut is None else cut.union(g)
    tx, ty, tz = TONGUE
    cut = cut.union(_box(p.FRONT_AXLE_X + tx - .3, 81, -ty - .3, ty + .3, z0 - 1, tz + .2))
    cut = cut.union(_cz(p.FRONT_AXLE_X + LOCK_X, 0, p.M3_PILOT / 2, z0, -5.9))
    wy, wz0, wz1 = WIRE_SLOT
    cut = cut.union(_box(ihx - 1, 81, -wy, wy, wz0, wz1).edges("|X").fillet(p.R_SMALL))
    s = s.cut(cut).cut(cut.rotate((0, 0, 0), (0, 0, 1), 180))
    # Shell latches
    s = s.cut(_both(_box(ihx - 1, 81, TONGUE_Y - 1.9, TONGUE_Y + 1.9, 13.2, 17.0)))
    fw = FINGER_W / 2 + .4
    win = _box(-fw, fw, -8, 5, HOOK_Z - .3, HOOK_Z + 3.7).edges("|Y").fillet(1.9).union(_box(-fw - .5, fw + .5, -8, -w + .05, HOOK_Z - 1, 30))
    s = s.cut(_finger_frame(win, 1)).cut(_finger_frame(win, -1))
    # Ports: USB on the right in front, power switch on the left behind
    x0, x1 = USB_X
    s = s.cut(_box(x0, x1, -60, -30, 11.3, 30).edges("|Y").fillet(p.R_SMALL)).cut(
        _opening((x0 + x1) / 2, x1 - x0, 20, 21.3).mirror("XZ"))
    # The switch gets a flat panel, sunk into the curved flank
    sx, sz = p.SWITCH
    pad = _box(SWITCH_X - sx / 2 - 3.5, SWITCH_X + sx / 2 + 3.5, SWITCH_Y - 1.8, 60, OPEN_Z - sz / 2 - 3.5, OPEN_Z + sz / 2 + 3.5)
    s = s.union(pad.intersect(solid))
    s = s.cut(_box(SWITCH_X - sx / 2 - 2, SWITCH_X + sx / 2 + 2, SWITCH_Y, 65, OPEN_Z - sz / 2 - 1.5, OPEN_Z + sz / 2 + 1.5)
              .edges("|Y").fillet(p.R_SMALL))
    s = s.cut(_box(SWITCH_X - sx / 2, SWITCH_X + sx / 2, 30, 65, OPEN_Z - sz / 2, OPEN_Z + sz / 2))
    return s


def _opening(x, w, h, z=OPEN_Z):
    """45 deg edge break round an opening in the left flank, along the local surface."""
    e, slope = p.EDGE, (body_half_width(x + 1) - body_half_width(x - 1)) / 2
    s = cq.Workplane("XZ", origin=(0, -e, 0)).sketch().rect(w, h).vertices().fillet(p.R_SMALL).finalize().extrude(-2 * e, taper=-45)
    return s.rotate((0, 0, 0), (0, 0, 1), float(np.degrees(np.arctan(slope)))).translate((x, body_half_width(x), z))


def _loft_plan(levels, half_x):
    """Ruled solid between two inset body plans at different heights."""
    wires = [_plan(d, half_x, z, z + 1).faces("<Z").wires().val() for d, z in levels]
    return cq.Workplane(obj=cq.Solid.makeLoft(wires, True))


def _section(x, d, z0):
    """Closed YZ wire of the body at x, inset by d, starting at height z0."""
    b, r, zr, rad = map(float, _station(x))
    dy, dz = r - b, zr - p.SHELL_BASE_Z
    ln = (dy * dy + dz * dz) ** .5
    uy, uz = dy / ln, dz / ln
    y_at = lambda z: b + dy / dz * (z - p.SHELL_BASE_Z) - d / uz
    top, rad = zr - d, rad - d
    turn = np.arccos(-uy)
    t = rad * float(np.tan(turn / 2))
    yc = y_at(top)
    a, m = (yc - uy * t, top - uz * t), (yc - t, top)
    cy, cz = yc - t, top - rad
    bis = np.array([(a[0] + m[0]) / 2 - cy, (a[1] + m[1]) / 2 - cz])
    bis = bis / np.linalg.norm(bis) * rad
    mid = (cy + float(bis[0]), cz + float(bis[1]))
    neg = lambda q: (-q[0], q[1])
    return (cq.Workplane("YZ", origin=(x, 0, 0)).moveTo(y_at(z0), z0).lineTo(*a).threePointArc(mid, m)
            .lineTo(*neg(m)).threePointArc(neg(mid), neg(a)).lineTo(-y_at(z0), z0).close().val())


def _body(d, x0, x1, z0, soften=0):
    xs = np.linspace(x0, x1, 13)
    s = cq.Workplane(obj=cq.Solid.makeLoft([_section(float(x), d, z0) for x in xs], False))
    k = 2 ** .5 * d                             # nose plane offset
    side = [(-100, 0), (80 - d, 0), (80 - d, NOSE_Z + d - k), (80 - 60, NOSE_Z + 60 - k), (-100, 120)]
    s = s.intersect(_xz(side, -80, 80).edges("|Y").edges(cq.selectors.NearestToPointSelector((80 - d, 0, NOSE_Z)))
                    .fillet(p.R_SMALL if d == 0 else 1.0))
    if soften:                                  # crease between nose, roof and sides
        s = s.faces(cq.selectors.NearestToPointSelector((70, 0, 34))).edges("not >X").fillet(soften)
    return s


@lru_cache(None)
def shell():
    t, zb = p.SHELL_WALL, p.SHELL_BASE_Z
    s = _body(0, -80.0, 80.0, zb, p.R_SMALL).cut(_body(t, -82.0, 81.0, zb - 3))
    win = cq.Workplane("XZ", origin=(0, 80, 0)).polyline(p.WINDOW_XZ).close().extrude(160).edges("|Y").fillet(p.WINDOW_R)
    s = s.cut(win)
    # Tail bead: a wide first layer, 45 deg inside
    x0, x1 = -80.0, -80.0 + p.SHELL_TAIL_T - t
    bead = _body(t - .1, x0, x1, zb).cut(cq.Workplane(obj=cq.Solid.makeLoft(
        [_section(x0, p.SHELL_TAIL_T, zb - 3), _section(x1, t, zb - 3)], True)))
    s = s.union(bead)
    # Grille: the rear face of the car. The slats lie flat on the bed and stiffen the opening
    for z in SLAT_Z:
        s = s.union(_box(x0, x0 + SLAT_D, -40, 40, z, z + SLAT_T).intersect(_body(t * .5, x0, x0 + 5, zb)))
    # Front tongues: ribs parallel to the nose, 45 deg underneath, with a toe under the tub rim
    hold = _body(t * .5, -80.0, 80.0, 0)        # trims ribs inside the skin
    for y in (TONGUE_Y, -TONGUE_Y):
        rib = _xz([(56, 34.4), (76.8, 13.6), (79.4, 13.6), (79.4, 16.4), (76.8, 16.4), (76.8, 21.8), (79, 24), (60, 43), (56, 43)],
                  y - 1.5, y + 1.5)
        upper = rib.intersect(hold).intersect(_box(0, 90, -40, 40, zb + .01, 90))
        lower = rib.intersect(_box(0, 90, -40, 40, 0, zb + .01))
        s = s.union(upper.union(lower))
    # Rear fingers: press the two buttons in the tub sides to release
    y1, hw = FINGER_Y1, FINGER_W / 2
    f = _box(-hw, hw, y1 - FINGER_T, y1, HOOK_Z, zb + 3)
    f = f.union(_yz([(y1 - .2, HOOK_Z), (y1 + .3, HOOK_Z), (y1 + FINGER_HOOK, HOOK_Z + 1.5), (y1 + FINGER_HOOK, HOOK_Z + 3.4),
                     (y1 - .2, HOOK_Z + 3.4)], .9 - hw, hw - .9))         # clear of the round window corners
    f = f.union(_yz([(y1 - FINGER_T, zb + .2), (y1 + 1.4, zb + .2), (y1 - 1.6, zb + 9), (y1 - FINGER_T - 2.2, zb + 9),
                     (y1 - FINGER_T - 1.2, zb + 5)], -hw, hw))
    return s.union(_finger_frame(f, 1)).union(_finger_frame(f, -1))


@lru_cache(None)
def battery_strap():
    """Orange TPU strap parameterized from mid-tub half-width so it hooks cleanly into the widened tub."""
    w0 = body_half_width(0.0)
    z = FLOOR_Z + p.BATTERY[2] + .1
    half = [(-1.5, w0 - 1.7), (-1.5, w0 + 0.2), (3, w0 + 0.2), (3, w0 - 2.4), (z + 2, w0 - 3.6)]
    low = [(z, w0 - 4.8), (1, w0 - 3.8), (1, w0 - 1.7)]
    top = [(y, zz) for zz, y in half]
    bot = [(y, zz) for zz, y in low]
    pts = top + [(-y, zz) for y, zz in reversed(top)] + [(-y, zz) for y, zz in reversed(bot)][0:] + bot
    return _yz(pts, -7.5, 7.5)


def _latch(x, t):
    """Windows in a sled wall that click over the nubs on the tub cross walls."""
    return _both(_box(x - 1, x + t + 1, 20.5, 31.5, CATCH_Z - .2, CATCH_Z + 2.3))


@lru_cache(None)
def signal_sled():
    """Front electronics sled: upper deck for ESP32-S3, lower floor for single centred DRV8833."""
    a, b = SLED_X
    t, z0, z1, hy = SLED_T, FLOOR_Z + .1, 3.4, 33.0
    s = _box(a, b, -hy, hy, z0, z0 + t).union(_box(a, a + t, -hy, hy, z0, z1 + t))
    s = s.union(_box(41.6, b, -hy, hy, z1, z1 + t)).union(_box(41.6, 43.0, -hy, hy, z1, z1 + 4.6))
    s = s.union(_box(b - 1.2, b, -12, 12, z0, z0 + 3))                          # keeps the single DRV8833 board in
    for y in (-18, 18):                                                         # wiring; diamond ends print unsupported
        s = s.cut(_yz([(y - 11, -7), (y - 4, 0), (y + 4, 0), (y + 11, -7), (y + 4, -14), (y - 4, -14)], a - 1, a + t + 1))
        s = s.cut(_xy([(48, y), (52, y - 9), (64, y - 9), (68, y), (64, y + 9), (52, y + 9)], z1 - 1, z1 + t + 1))
    s = s.cut(_latch(a, t))
    for y in p.BATTERY_CELL_Y:                                                  # the battery tabs lift out here
        s = s.cut(_xy([(41, y - 7.2), (44.2, y - 4), (44.2, y + 4), (41, y + 7.2)], z1 - 1, z1 + 6))
    for y in (-30, 30):                                                         # cable tie slots
        s = s.cut(_box(46, 48, y - 2, y + 2, z1 - 1, z1 + t + 1)).cut(_box(67, 69, y - 2, y + 2, z1 - 1, z1 + t + 1))
    return s


@lru_cache(None)
def power_sled():
    """Rear electronics sled: BMS + fuse + 1000 uF cap on floor, 3.2V motor buck on lower shelf, 5.0V buck on upper shelf."""
    a, b = -SLED_X[1], -SLED_X[0]
    t, z0, hy = SLED_T, FLOOR_Z + .1, 32.0
    levels, c = (5.4, 22.6), -SHELF_X           # the upper wall stands further in, above the battery wires
    s = _box(a, b, -hy, hy, z0, z0 + t).union(_box(b - t, b, -hy, hy, z0, levels[0] + t))
    s = s.union(_box(c - t, c, -hy, hy, levels[0], levels[1] + 6))
    s = s.union(_box(a, a + 1.2, -13, 13, z0, z0 + 3))
    for z, bx in zip(levels, (b, c)):
        s = s.union(_box(a, c, -hy, hy, z, z + t)).union(_box(a, a + 1.2, -hy, hy, z, z + t + 2))
        s = s.union(_xz([(bx - t, z), (bx - t, z - 2.2), (bx - t - 2.2, z)], -hy, hy))
        for y in (-15, 15):                                                     # air
            s = s.cut(_xy([(-66, y), (-62, y - 9), (-54, y - 9), (-50, y), (-54, y + 9), (-62, y + 9)], z - 1, z + t + 1))
        for y in (0,):
            s = s.cut(_box(-51, -49, y - 2, y + 2, z - 1, z + t + 1)).cut(_box(-68, -66, y - 2, y + 2, z - 1, z + t + 1))
    for z in (-5, 14):
        for y in (-16, 16):
            s = s.cut(_yz([(y - 11, z), (y - 5, z + 5), (y + 5, z + 5), (y + 11, z), (y + 5, z - 5), (y - 5, z - 5)], b - t - 1, c + 1))
    s = s.cut(_latch(b - t, t))
    # 8x6 mm rear motor-wire exit notch through the rear edge of the 3.2V motor buck shelf (aligned with tub rear wire slot)
    nw, nh = MOTOR_WIRE_NOTCH
    s = s.cut(_box(a - 1, a + 1.45, -nw / 2, nw / 2, levels[0] + t - nh + 2.0, levels[0] + t + 2.0 + .5))
    return s.cut(_box(a - 1, c - t - .4, 20.5, 60, OPEN_Z - 10.8, OPEN_Z + 10.8))      # rocker switch body


# --- bought-part dummies and assembly ----------------------------------------
def electronics():
    bx, by, bz = p.BATTERY
    out = [("battery", "green", _box(-bx / 2, bx / 2, -by / 2, by / 2, FLOOR_Z, FLOOR_Z + bz))]
    # Room for tabs, series links, balance leads and pack wires at both ends of the longest holder, clear of the stops
    x0, x1, z = bx / 2 + p.BATTERY_CLEAR, bx / 2 + p.BATTERY_CLEAR + p.BATTERY_WIRE - .01, FLOOR_Z + BAY_H + .1
    w = _box(x0, x1, -by / 2, by / 2, z, FLOOR_Z + bz)
    for y in p.BATTERY_CELL_Y:
        w = w.union(_box(x0, x1, y - 8.4, y + 8.4, FLOOR_Z + .5, z))
    w = w.intersect(_plan(p.TUB_WALL + .2, 60, FLOOR_Z, 20))
    out += [("battery_wires_front", "red", w), ("battery_wires_rear", "red", w.mirror("YZ"))]
    out.append(("esp32", "blue", _box(43.2, 43.2 + p.ESP32[0], -p.ESP32[1] / 2, p.ESP32[1] / 2, 5.05, 5.05 + p.ESP32[2])))
    zf = FLOOR_Z + .1 + SLED_T + .05
    # Single DRV8833 (both H-bridges paralleled for the single 3V N20 motor), centred on signal_sled floor
    dx, dy, dz = p.DRV8833
    out.append(("driver_1", "red", _box(51.0, 51.0 + dx, -dy / 2, dy / 2, zf, zf + dz)))
    out.append(("bms", "blue", _box(-69, -69 + p.BMS[0], -p.BMS[1] / 2, p.BMS[1] / 2, zf, zf + p.BMS[2])))
    # Lower shelf: 3.2V motor buck (shifted -Y away from rocker switch); upper shelf: 5.0V ESP32 & SG90 buck
    for name, z, y in (("buck_3v", 5.4, -4.0), ("buck_5v", 22.6, 0.0)):
        bx_, by_, bz_ = p.BUCK
        zz = z + SLED_T + .05
        out.append((name, "red", _box(-70, -70 + bx_, y - by_ / 2, y + by_ / 2, zz, zz + bz_)))
    d, ln = p.CAPACITOR
    zc = zf + p.BMS[2] + d / 2 + .1
    out.append(("capacitor", "metal", cq.Workplane("XZ", origin=(-62, 18, 0)).center(0, zc).circle(d / 2).extrude(ln)))
    out.append(("fuse", "metal", _box(-56.6, -56.6 + FUSE[0], -30, -30 + FUSE[1], zf + p.BMS[2] + .1, zf + p.BMS[2] + .1 + FUSE[2])))
    sx, sz = p.SWITCH
    out.append(("switch", "metal",
                _box(SWITCH_X - sx / 2 + .2, SWITCH_X + sx / 2 - .2, 22, SWITCH_Y + .1, OPEN_Z - sz / 2 + .2, OPEN_Z + sz / 2 - .2).union(
                    _box(SWITCH_X - sx / 2 - 1.2, SWITCH_X + sx / 2 + 1.2, SWITCH_Y, SWITCH_Y + 1.2,
                         OPEN_Z - sz / 2 - .8, OPEN_Z + sz / 2 + .8).edges("|Y").fillet(1.5))))
    return out


FRONT_AXLE_PARTS = ("front_module", "front_shock_deck", "front_skid_plate", "servo_lid", "bumper")
REAR_AXLE_PARTS = ("rear_module", "rear_shock_deck", "rear_skid_plate", "rear_bumper_clip", "bumper")
AXLE_PARTS = tuple(dict.fromkeys(FRONT_AXLE_PARTS + REAR_AXLE_PARTS))


def axle_parts(end):
    if end == "front":
        return FRONT_AXLE_PARTS
    if end == "rear":
        return REAR_AXLE_PARTS
    raise ValueError(f"Unknown end={end!r}; expected 'front' or 'rear'")


def to_front(shape):
    """Front axle frame to car frame."""
    return shape.translate((p.FRONT_AXLE_X, 0, 0))


def to_rear(shape):
    """Rear frame to car frame (no 180-deg rotation; +X is forward in both frames)."""
    return shape.translate((p.REAR_AXLE_X, 0, 0))


def to_axle(shape, end):
    """Front or rear frame to car frame."""
    if end == "front":
        return to_front(shape)
    if end == "rear":
        return to_rear(shape)
    raise ValueError(f"Unknown end={end!r}; expected 'front' or 'rear'")


def chassis(with_electronics=True):
    out = []
    for n in FRONT_AXLE_PARTS:
        name = "front_bumper" if n == "bumper" else n
        out.append((name, MATERIAL[n][1], to_front(PRINTED[n]())))
    for n in REAR_AXLE_PARTS:
        s = PRINTED[n]()
        if n == "bumper":
            s = s.rotate((0, 0, 0), (0, 0, 1), 180)
            name = "rear_bumper"
        else:
            name = n
        out.append((name, MATERIAL[n][1], to_rear(s)))
    out += [(n, MATERIAL[n][1], PRINTED[n]()) for n in PRINTED if n not in AXLE_PARTS]
    return out + (electronics() if with_electronics else [])


def _pose(axis=None, deg=0):
    def f(shape):
        if axis:
            shape = shape.rotate((0, 0, 0), axis, deg)
        return shape.translate((0, 0, -shape.val().BoundingBox().zmin))
    return f


PRINTED = {
    "front_module": front_module,
    "front_shock_deck": front_shock_deck,
    "front_skid_plate": front_skid_plate,
    "servo_lid": servo_lid,
    "bumper": bumper,
    "rear_module": rear_module,
    "rear_shock_deck": rear_shock_deck,
    "rear_skid_plate": rear_skid_plate,
    "rear_bumper_clip": rear_bumper_clip,
    "tub": tub,
    "shell": shell,
    "battery_strap": battery_strap,
    "signal_sled": signal_sled,
    "power_sled": power_sled,
}
PRINT_POSE = {
    "front_module": _pose(),
    "front_shock_deck": _pose(),
    "front_skid_plate": _pose(),
    "servo_lid": _pose((0, 1, 0), 135),
    "bumper": _pose((1, 0, 0), 180),
    "rear_module": _pose(),
    "rear_shock_deck": _pose(),
    "rear_skid_plate": _pose(),
    "rear_bumper_clip": _pose(),
    "tub": _pose(),
    "shell": _pose((0, 1, 0), -90),
    "battery_strap": _pose((0, 1, 0), 90),
    "signal_sled": _pose((1, 0, 0), 90),
    "power_sled": _pose((1, 0, 0), 90),
}
MATERIAL = {
    "front_module": ("PETG", "charcoal"),
    "front_shock_deck": ("PETG", "charcoal"),
    "front_skid_plate": ("PETG", "charcoal"),
    "servo_lid": ("PETG", "white"),
    "bumper": ("TPU", "black"),
    "rear_module": ("PETG", "charcoal"),
    "rear_shock_deck": ("PETG", "charcoal"),
    "rear_skid_plate": ("PETG", "charcoal"),
    "rear_bumper_clip": ("PETG", "charcoal"),
    "tub": ("PETG", "charcoal"),
    "shell": ("PETG", "white"),
    "battery_strap": ("TPU", "orange"),
    "signal_sled": ("PETG", "charcoal"),
    "power_sled": ("PETG", "charcoal"),
}
QTY = {
    "front_module": 1,
    "front_shock_deck": 1,
    "front_skid_plate": 1,
    "servo_lid": 1,
    "bumper": 2,
    "rear_module": 1,
    "rear_shock_deck": 1,
    "rear_skid_plate": 1,
    "rear_bumper_clip": 1,
    "tub": 1,
    "shell": 1,
    "battery_strap": 1,
    "signal_sled": 1,
    "power_sled": 1,
}

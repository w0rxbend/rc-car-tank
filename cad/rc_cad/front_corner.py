"""Front free-wheeling corner: 6804Z (20x32x7) steel ball bearing on a solid Z-symmetric spindle.

Corner frame: X forward, Y outboard, Z up, origin at the wheel centre.
Every non-tire/non-wheel part is Z-symmetric, so one STL serves left and right.
Shared tire and orange PETG rim_ring serve all 4 wheels (front and rear).
"""
import math

import cadquery as cq
from . import params as p

# --- Private to this file ---
RIM_RELIEF_Y = (-16.5, 10.0)        # inside of the barrel, thinned to RIM_WALL between two beads
GROOVE_HALF, GROOVE_T = 4.0, 1.0    # tire groove in the rim
WEB_T = 4.2                         # axial thickness of the 45 deg spoke cone
RIB_T = 1.4                         # ribs inside the tire
RING_R = (34.6, 37.6)               # accent ring on the rim lip; its outer edge holds the tire bead
RING_T = 1.6
LEG_R, LEG_W, LEG_Y0 = (35.0, 37.0), 6.0, 11.0      # ring legs: half in the rim, half in the tire
LEG_BARB = 0.6                      # snaps into the soft tire bead
SCREW_DEG = tuple(i * 360 / p.PLATE_SCREW_N for i in range(p.PLATE_SCREW_N))

# 6804Z race & shield dimensions (for bought-part solid and bearing-isolation verification)
BRG_INNER_RACE_OD = 23.8            # nominal 6804Z inner-race shoulder OD (>= FRONT_SHOULDER_D = 22.8)
BRG_OUTER_RACE_ID = 28.2            # nominal 6804Z outer-race shoulder ID (<= FRONT_LIP_ID = 29.2)
BRG_SHIELD_RECESS = 0.4             # shield inset from both bearing faces


# --- Shared geometry helpers --------------------------------------------------

def cyl(d, y0, y1, x=0.0, z=0.0):
    """Cylinder along Y from y0 to y1."""
    return cq.Workplane("XZ", origin=(x, y0, z)).circle(d / 2).extrude(-(y1 - y0))


def box(sx, sz, y0, y1):
    return cq.Workplane("XY").box(sx, y1 - y0, sz).translate((0, (y0 + y1) / 2, 0))


def block(x, y, z):
    """Box from three (min, max) pairs."""
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False).translate(
        (x[0], y[0], z[0]))


def vcyl(d, x, y, z0, z1):
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


def spin(points):
    """Revolve an (r, y) polygon around the wheel axis."""
    return cq.Workplane("XY").polyline(points).close().revolve(360, (0, 0, 0), (0, 1, 0))


def turn(shape, deg):
    """Rotate around the wheel axis."""
    return shape.rotate((0, 0, 0), (0, 1, 0), deg)


def steer(shape, deg):
    """Rotate around the kingpin axis."""
    return shape.rotate((0, p.PIVOT_Y, 0), (0, p.PIVOT_Y, 1), deg)


# --- Bought part: 6804Z ball bearing ------------------------------------------

def bearing_6804():
    """6804Z / 6804ZZ steel ball bearing (20x32x7) with recessed shields."""
    y0, y1 = p.FRONT_BRG_Y0, p.FRONT_BRG_Y1
    outer = cyl(p.FRONT_BRG_OD, y0, y1).cut(cyl(BRG_OUTER_RACE_ID, y0 - 1, y1 + 1))
    inner = cyl(BRG_INNER_RACE_OD, y0, y1).cut(cyl(p.FRONT_BRG_ID, y0 - 1, y1 + 1))
    shield = cyl(BRG_OUTER_RACE_ID + 0.2, y0 + BRG_SHIELD_RECESS, y1 - BRG_SHIELD_RECESS).cut(
        cyl(BRG_INNER_RACE_OD - 0.2, y0, y1))
    return outer.union(inner).union(shield)


# --- Front upright & spindle cap ----------------------------------------------

def front_upright():
    """Solid Z-symmetric spindle for 6804Z bearing. Prints inboard face down without support."""
    # Journal stops 0.15 mm short of FRONT_BRG_Y1 so spindle_cap clamps the inner race, not plastic.
    tube_end, y_in = p.FRONT_BRG_Y1 - 0.15, p.TUBE_Y_IN
    body = cyl(p.FRONT_BRG_ID - p.SEAT_CLEAR, p.FRONT_BRG_Y0, tube_end)
    body = body.union(cyl(p.FRONT_SHOULDER_D, y_in, p.FRONT_BRG_Y0))
    pillar = cq.Workplane("XY").box(10, 9, 2 * p.PIVOT_Z).edges("|Z").fillet(2)
    body = body.union(pillar.translate((0, p.PIVOT_Y, 0)))
    # 45 deg gussets: the pillars print without support, inboard end down.
    y_p = p.PIVOT_Y - 2.5
    drop = y_p - y_in
    for s in (1, -1):
        g = (cq.Workplane("YZ", origin=(-5, 0, 0))
             .polyline([(y_in, 0), (y_in, s * (p.PIVOT_Z - drop)), (y_p, s * p.PIVOT_Z), (y_p, 0)])
             .close().extrude(10))
        body = body.union(g)
    ax, ay = p.STEER_ARM
    arm = (cq.Workplane("XY", origin=(0, 0, -2.5))
           .polyline([(-6, -11), (ax - 3.5, ay + 2.8), (ax, y_in), (-6, y_in)])
           .close().extrude(5))
    body = body.union(arm).union(vcyl(9, ax, ay, -2.5, 2.5))

    # Central M3x12 pilot bore for spindle_cap (screw tip reaches y = -1.0; bore ends at -2.5).
    body = body.cut(cyl(p.M3_PILOT, -2.5, tube_end + 1.0))
    for s in (1, -1):
        z0, z1 = sorted((s * 11.0, s * (p.PIVOT_Z + 1)))
        body = body.cut(vcyl(p.PIVOT_PILOT, 0, p.PIVOT_Y, z0, z1))
    return body.cut(vcyl(p.PIVOT_PILOT, ax, ay, -5, 5))


def spindle_cap():
    """Stationary inner-race clamp disc (1x M3x12 center button-head screw). Never touches shield or outer race."""
    y0, y1 = p.FRONT_BRG_Y1, p.FRONT_BRG_Y1 + p.FRONT_SPINDLE_CAP_T
    return cyl(p.FRONT_SHOULDER_D, y0, y1).cut(cyl(p.M3_CLEAR, y0 - 1, y1 + 1))


# --- Front rim & hub cap ------------------------------------------------------

def _plate_holes(d, y0, y1):
    out = None
    for a in SCREW_DEG:
        h = turn(cyl(d, y0, y1, x=p.FRONT_PLATE_SCREW_R), a)
        out = h if out is None else out.union(h)
    return out


def _kingpin_key():
    """Radial key hole on the steering axis, in a gap of the tread."""
    return vcyl(p.KINGPIN_KEY_D, 0, p.PIVOT_Y, p.RIM_ID / 2 - 2, p.TIRE_OD / 2 + 1)


def front_rim():
    """6-spoke front rim for 6804Z bearing. Prints outboard face down; 45 deg spoke cone."""
    w = p.WHEEL_W / 2
    hr, ri, ro = p.FRONT_HOUSING_OD / 2, p.RIM_ID / 2, p.RIM_OD / 2
    ring = cyl(2 * ro, -w, w).cut(cyl(2 * ri, -w, w))
    # Groove that locks the tire sideways.
    g, gt = GROOVE_HALF, GROOVE_T
    ring = ring.cut(cyl(2 * ro, -g, g).cut(cyl(2 * (ro - gt), -g, g)))
    # Even wall behind it, with 45 deg steps so it prints without support.
    (y0, y1), r1 = RIM_RELIEF_Y, ro - p.RIM_WALL
    r0, e = r1 - gt, g + p.RIM_WALL
    ring = ring.cut(spin([(ri - 1, y0), (ri, y0), (r1, y0 + r1 - ri), (r1, -e), (r0, gt - e), (r0, e - gt), (r1, e),
                          (r1, y1 - r1 + ri), (ri, y1), (ri - 1, y1)]))
    c = w - ri - 0.5                        # outboard cone surface: y = r + c
    s1 = p.FRONT_HOUSING_Y1
    web = spin([(hr - 0.5, s1), (s1 - c, s1), (ri + 0.5, w), (ri + 0.5, w - WEB_T),
                (hr - 0.5, hr - 0.5 + c - WEB_T)])
    # Six windows; the spokes between them line up with the 3 hub-cap screws.
    n = p.RIM_WINDOWS
    (r0, r1), (w0, w1) = p.FRONT_WINDOW_R, p.FRONT_SPOKE_W
    pts = []
    for r, sw, side in ((r0, w0, -1), (r1, w1, -1), (r1, w1, 1), (r0, w0, 1)):
        a = math.pi / n - math.asin(sw / 2 / r)
        pts.append((r * math.cos(a), side * r * math.sin(a)))
    window = (cq.Workplane("XZ").polyline(pts).close().extrude(40, both=True)
              .edges("|Y").fillet(p.FRONT_WINDOW_FILLET))
    for i in range(n):
        web = web.cut(turn(window, 360 / n * (i + 0.5)))
    housing_y0 = p.FRONT_BRG_Y0 - p.FRONT_LIP_T
    body = ring.union(web).union(cyl(2 * hr, housing_y0, s1))
    body = body.cut(cyl(p.FRONT_LIP_ID, housing_y0 - 5, 20))
    body = body.cut(cyl(p.FRONT_BRG_OD + p.SEAT_CLEAR, p.FRONT_BRG_Y0, 20))
    for a in LEG_DEG:                       # hidden by the orange accent ring
        body = body.cut(turn(_ring_leg(.15), a))
    body = body.cut(_kingpin_key())
    return body.cut(_plate_holes(p.M3_PILOT, housing_y0 - 1, s1 + 1))


def front_hub_cap():
    """Rotating outboard dust cap & outer-race retainer (3x M3x12). Prints outboard face down without support."""
    y0 = p.FRONT_HOUSING_Y1
    y1 = y0 + p.FRONT_PLATE_T
    ro = p.FRONT_HOUSING_OD / 2
    top = p.FRONT_BOSS_Y1
    flare = p.FRONT_PLATE_FLARE_Y
    body = spin([(0, y0), (ro, y0), (ro, flare), (ro - (top - flare), top), (0, top)])
    # Subtle decorative groove on outer face matching RC-car aesthetic.
    body = body.cut(cyl(25.0, top - 0.6, top + 1).cut(cyl(23.0, top - 0.6, top + 1)))
    # Retention spigot captures the 6804 outer race only (y = 8.0..10.6).
    spigot = cyl(p.FRONT_BRG_OD - 0.15, p.FRONT_BRG_Y1, y0 + 0.1).cut(
        cyl(p.FRONT_LIP_ID, p.FRONT_BRG_Y1 - 1, y0 + 1))
    body = body.union(spigot)
    # Central clearance pocket clears stationary spindle_cap and its M3 button head.
    body = body.cut(cyl(p.FRONT_CAP_POCKET_D, p.FRONT_BRG_Y1 - 1, p.FRONT_CAP_POCKET_Y))
    body = body.cut(_plate_holes(p.M3_CLEAR, y0 - 1, top + 1))
    head = cyl(p.M3_CBORE_D, y1, top + 1, x=p.FRONT_PLATE_SCREW_R).union(
        block((p.FRONT_PLATE_SCREW_R, ro + 2), (y1, top + 1), (-p.M3_CBORE_D / 2, p.M3_CBORE_D / 2)))
    for a in SCREW_DEG:
        body = body.cut(turn(head, a))
    return body


def wheel_sweep():
    """Everything front_rim, front_hub_cap, tire and rim_ring can touch at any spin angle."""
    w, hr, ri, ro = p.WHEEL_W / 2, p.FRONT_HOUSING_OD / 2, p.RIM_ID / 2, p.RIM_OD / 2
    c, face = w - ri - 0.5, w + RING_T
    y_in = p.FRONT_BRG_Y0 - p.FRONT_LIP_T
    lugs = _lug_outline(-1)[::-1] + _lug_outline(1)[1:]
    # The corners of a lug stand further out than the middle of its flat faces.
    tread = [(min(p.TIRE_OD / 2, r + .35), y) for r, y in lugs]
    return spin([(p.FRONT_LIP_ID / 2, y_in), (hr, y_in), (hr, hr + c - WEB_T), (ri, ri + c - WEB_T), (ri, -w),
                 (ro, -w), (_tr(38.0), p.TIRE_Y[0]), *tread, (_bulge(.2), p.TIRE_Y[1]), (RING_R[1], face),
                 (p.FRONT_LIP_ID / 2, face)])


# --- Shared tire and accent ring (used on all 4 wheels) -----------------------

PITCH = 360 / p.TIRE_LUGS
PHASE = .5                  # puts the key hole on +Z between two ribs and two inboard lugs
LUG_HALF = 4.9              # half width of the wide flat faces
LEG_DEG = tuple(PITCH * (2 * i + PHASE) for i in range(p.RING_LEGS))
_K = (p.TIRE_OD - p.RIM_OD) / 28, p.TIRE_W / 44     # drawn at 100 x 44 mm and scaled to TIRE_OD x TIRE_W


def _tr(r):
    ro = p.RIM_OD / 2
    return ro + (r - ro) * _K[0]


def _ty(y):
    """y from the middle of the tread."""
    return sum(p.TIRE_Y) / 2 + y * _K[1]


def _bulge(u):
    """Radius on the outboard sidewall: 0 beside the accent ring, 1 at the tread."""
    r = RING_R[1] + .3
    return r + u * (_tr(44) - r)


def _ring_leg(grow=0.0):
    (r0, r1), w = LEG_R, LEG_W / 2 + grow
    return block((r0 - grow, r1 + grow), (LEG_Y0 - 2 * grow, p.WHEEL_W / 2 + .5), (-w, w))


def _leg_barb(grow=0.0):
    r, y, w = LEG_R[1], LEG_Y0, LEG_W / 2 + grow
    b = LEG_BARB + grow
    return (cq.Workplane("XY", origin=(0, 0, -w)).polyline(
        [(r - .5, y - grow), (r + .1, y - grow), (r + b, y + .9 - grow), (r + b, y + 1.4),
         (r - .1, y + 1.5 + b), (r - .5, y + 2.1)])
        .close().extrude(2 * w))


def rim_ring():
    """Orange PETG accent ring. Snaps on last, covers the tire bead edge and keys tire to rim. Prints face down."""
    (r0, r1), y0 = RING_R, p.WHEEL_W / 2
    y1, e = y0 + RING_T, p.EDGE
    body = spin([(r0, y0), (r1, y0), (r1, y1 - e), (r1 - e, y1), (r0 + e / 2, y1), (r0, y1 - e / 2)])
    leg = _ring_leg().intersect(cyl(2 * LEG_R[1], 0, 30)).union(_leg_barb())
    for a in LEG_DEG:
        body = body.union(turn(leg, a))
    return body


def _lug_outline(side):
    """(r, y) of the outer faces of a shoulder lug, from the crown over the shoulder to the end on the sidewall."""
    top = math.sqrt((p.TIRE_OD / 2) ** 2 - LUG_HALF ** 2)         # flat faces: their corners touch TIRE_OD
    if side > 0:
        pts = [(49.0, 13.5), (46.6, 18.0), (44.4, 21.0), (43.2, 22.0), (41.6, 22.0)]
    else:                       # on the print bed: nothing flatter than 45 deg, ends in the flat first-layer ring
        pts = [(49.0, -13.8), (46.6, -17.8), (42.4, -22.0), (41.6, -22.0)]
    return [(top, _ty(0)), (top, _ty(side * 9.0))] + [(_tr(r), _ty(y)) for r, y in pts]


def _lug(points, r0, r1):
    """Faceted block: a polygon (tangent, y) with drafted sides and a bevelled top, standing on the carcass."""
    cx, cy = (sum(q[i] for q in points) / len(points) for i in (0, 1))
    wires = []
    for r, k in ((r0, 1.10), (r1 - 1.0, 1.0), (r1, .82)):
        # polygons lie across +X; tangent runs along Z
        pts = [cq.Vector(r, _ty(cy + (y - cy) * k), cx + (t - cx) * k) for t, y in points]
        wires.append(cq.Wire.makePolygon(pts, close=True))
    return cq.Workplane(obj=cq.Solid.makeLoft(wires, True))


# Outlines of the lugs on the outboard half, (tangent, y) in mm. Every edge facing the bed rises >= 45 deg.
CENTRE_LUG = ((-6.2, 2.6), (0.0, -3.6), (6.0, 2.4), (6.0, 5.6), (1.4, 10.2))
SHOULDER_LUG = ((-5.1, 11.6), (-0.4, 6.8), (4.4, 11.6), (4.4, 15.0), (3.8, 23.0), (-3.8, 23.0), (-5.1, 15.0))


def _lugs():
    """One solid per lug: angular centre blocks in two interlocking rows, long lugs over both shoulders."""
    top = math.sqrt((p.TIRE_OD / 2) ** 2 - LUG_HALF ** 2)
    out = []
    for side in (1, -1):
        centre = _lug([(side * t, side * y) for t, y in CENTRE_LUG][::side], _tr(43), top)
        outline = _lug_outline(side)
        root = [(_tr(r), _ty(side * y)) for r, y in ((41.6, 20.0), (43.0, 14.0), (43.0, 0.0))]      # inside the carcass
        env = (cq.Workplane("XY", origin=(0, 0, -20)).polyline(outline + root)
               .close().extrude(40))
        long = _lug([(side * t, side * y) for t, y in SHOULDER_LUG][::side], _tr(38.5), top + 1.0).intersect(env)
        for i in range(p.TIRE_LUGS):
            # half a pitch apart left and right; the key hole on +Z lies between two inboard shoulder lugs
            half = PHASE + (.5 if side > 0 else 0.0)
            out += [turn(long, PITCH * (i + half)), turn(centre, PITCH * (i + half + .5))]
    return out


def tire():
    """Hollow TPU crawler tire. Prints on its inboard side without support; ribs carry the load to the rim."""
    ro, w = p.RIM_OD / 2, p.WHEEL_W / 2
    y0, y1 = p.TIRE_Y
    rc = _tr(44.0)
    # Round carcass: 45 deg off the bed, bulging past the rim outboard.
    q = lambda r, y: (_tr(r), _ty(y))
    body = (cq.Workplane("XY").moveTo(ro, -w).lineTo(_tr(38.0), y0).lineTo(*q(41.36, -22))
            .threePointArc(q(43.31, -19.08), q(44, -15.64)).lineTo(*q(44, 12.0))
            .threePointArc((_bulge(.79), _ty(17.4)), (_bulge(.35), _ty(20.5)))
            .threePointArc((_bulge(.14), _ty(20.4)), (_bulge(.06), _ty(19.2)))
            .lineTo(RING_R[1] + .3, w + .6).lineTo(RING_R[1] + .3, w).lineTo(ro, w).close()
            .revolve(360, (0, 0, 0), (0, 1, 0)))
    # Hollow between two beads. Its outboard end is a 45 deg roof when printed.
    ri, t = rc - p.TIRE_WALL, p.TIRE_WALL
    bead = 3.6
    end = w - bead
    solid = spin([(ro - 1, -w + bead), (ro, -w + bead), (_tr(38.0) + .5, y0 + t), (_tr(41.0), y0 + t + .2),
                  (ri, _ty(-15.4)), (ri, end - ri + ro), (ro, end), (ro - 1, end)])
    # Ribs: thin ones, and a thick one round every leg of the ring. A tongue on each sits in the rim groove.
    for i in range(p.TIRE_LUGS):
        half = LEG_W / 2 + 1.3 if i % 2 == 0 else RIB_T / 2
        solid = solid.cut(turn(block((ro, rc), (y0, y1), (-half, half)), PITCH * (i + PHASE)))
        solid = solid.cut(turn(block((ro - 0.9, ro), (-3.8, 3.8), (-half, half)), PITCH * (i + PHASE)))
    body = body.union(cyl(p.RIM_OD, -3.8, 3.8).cut(cyl(p.RIM_OD - 1.8, -3.8, 3.8))).cut(solid)
    for a in LEG_DEG:
        body = body.cut(turn(_ring_leg(.1).union(_leg_barb(.1)), a))
    body = cq.Workplane(obj=body.val().fuse(*(s.val() for s in _lugs())).clean())
    return body.cut(_kingpin_key())


# --- Bench fixture & 6804 bearing fit coupon ----------------------------------

def bench_fork():
    """Fixture standing in for the wishbones: clamp it to a table and spin one front 6804 corner."""
    back = -44.0
    plate = cq.Workplane("XY").box(36, 6, 76).translate((0, back - 3, 0))
    z0 = p.PIVOT_Z + 0.5
    body = plate
    for s in (1, -1):
        arm = (cq.Workplane("XY").box(10, p.PIVOT_Y - back, 5)
               .translate((0, (p.PIVOT_Y + back) / 2, s * (z0 + 2.5))))
        lo, hi = sorted((s * z0, s * (z0 + 5)))
        arm = arm.union(vcyl(10, 0, p.PIVOT_Y, lo, hi)).cut(
            vcyl(p.M3_PIVOT, 0, p.PIVOT_Y, lo - 1, hi + 1))
        body = body.union(arm)
    for x in (12, -12):
        for z in (33, -33):
            body = body.cut(cyl(4.3, back - 7, back + 1, x, z))
    return body


def _dots(n, x, y, z):
    """n small dimples: 1 = tightest fit."""
    out = None
    for i in range(n):
        d = vcyl(1.2, x + (i - (n - 1) / 2) * 2.0, y, z - 0.6, z + 1)
        out = d if out is None else out.union(d)
    return out


def coupon_bearing():
    """6804Z fit coupon: 32.00/32.05/32.15 bore rings + 20.00/19.95/19.85 stepped spindle post + M3 pilot hole."""
    h = p.FRONT_BRG_W
    ring_od = 40.0
    step_x = 38.0
    body = None
    for i, bore in enumerate((32.00, 32.05, 32.15)):
        cx = i * step_x
        ring = vcyl(ring_od, cx, 0, 0, h).cut(vcyl(bore, cx, 0, -1, h + 1))
        ring = ring.cut(_dots(i + 1, cx, 18.0, h))
        body = ring if body is None else body.union(ring)
    # Stepped spindle post placed clear of middle ring so a 32 mm OD bearing slides all the way to z = 2.0.
    px, py = step_x, -38.0
    post = vcyl(p.FRONT_SHOULDER_D, px, py, 0, 2.0)
    for i, od in enumerate((20.00, 19.95, 19.85)):
        post = post.union(vcyl(od, px, py, 2.0 + 5.0 * i, 7.0 + 5.0 * i))
    post = post.cut(vcyl(p.M3_PILOT, px, py, 5.0, 18.0))
    # Low flat bridge joins post to middle ring outer wall (y = -20..-16.025), staying clear of the bore.
    bridge = block((px - 1.2, px + 1.2), (py, -17.5), (0.0, 1.2))
    return body.union(post).union(bridge)


# --- Print data ---------------------------------------------------------------

def on_bed(shape):
    return shape.translate((0, 0, -shape.val().BoundingBox().zmin))


def _y_up(shape):       # inboard end on the bed
    return on_bed(shape.rotate((0, 0, 0), (1, 0, 0), 90))


def _y_down(shape):     # outboard face on the bed
    return on_bed(shape.rotate((0, 0, 0), (1, 0, 0), -90))


PRINTED = {
    "front_upright": front_upright,
    "spindle_cap": spindle_cap,
    "front_rim": front_rim,
    "front_hub_cap": front_hub_cap,
    "rim_ring": rim_ring,
    "tire": tire,
    "bench_fork": bench_fork,
    "coupon_bearing": coupon_bearing,
}
PRINT_POSE = {
    "front_upright": _y_up,
    "spindle_cap": _y_down,
    "front_rim": _y_down,
    "front_hub_cap": _y_down,
    "rim_ring": _y_down,
    "tire": _y_up,
    "bench_fork": _y_up,
    "coupon_bearing": on_bed,
}
MATERIAL = {
    "front_upright": ("PETG", "charcoal"),
    "spindle_cap": ("PETG", "charcoal"),
    "front_rim": ("PETG", "charcoal"),
    "front_hub_cap": ("PETG", "charcoal"),
    "rim_ring": ("PETG", "orange"),
    "tire": ("TPU", "black"),
    "bench_fork": ("PETG", "charcoal"),
    "coupon_bearing": ("PETG", "charcoal"),
}
QTY = {
    "front_upright": 2,
    "spindle_cap": 2,
    "front_rim": 2,
    "front_hub_cap": 2,
    "rim_ring": 4,
    "tire": 4,
    "bench_fork": 1,
    "coupon_bearing": 1,
}
BOUGHT = {"bearing_6804": bearing_6804}
ROTATING = ("front_rim", "front_hub_cap", "rim_ring", "tire")
STEERED = ("front_upright", "spindle_cap", "bearing_6804") + ROTATING


def parts():
    return {k: f() for k, f in {**PRINTED, **BOUGHT}.items()}

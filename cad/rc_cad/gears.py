"""2-stage step-up involute spur gears for the RWD live rear axle.

Rear frame: X forward, Y left, Z up.
Individual gear functions are built centred on (X=0, Z=0) at their native rear-frame Y planes,
so they can be inspected/tested standalone and placed directly on MOTOR_SHAFT_XZ, LAYSHAFT_XZ,
and AXLE_SHAFT_XZ by rear_drive.py.
"""
import math

import cadquery as cq
from . import params as p

# --- Private constants ---
STAGE1_HUB_OD = 9.0                     # D-shaft boss on gear_stage1_drive (Y = 5.45..6.20 -> 7.75 mm engagement)
STAGE1_HUB_Y1 = p.MOTOR_BODY_Y[1] + p.SHAFT_L   # +6.20 mm (flush with N20 D-shaft tip)
D_SHAFT_CLEAR = 0.12                    # snug press/slide fit on 3.0 mm N20 D-shaft
COUPON_BASE_T = 3.0
COUPON_GEAR_W = 4.0
COUPON_PIN_D = 2.95
COUPON_PIN_H = 6.5


# --- Shared geometry helpers ----------------------------------------------------

def cyl(d, y0, y1, x=0.0, z=0.0):
    """Cylinder along Y from y0 to y1."""
    return cq.Workplane("XZ", origin=(x, y0, z)).circle(d / 2).extrude(-(y1 - y0))


def vcyl(d, x, y, z0, z1):
    """Cylinder along Z from z0 to z1."""
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


def block(x, y, z):
    """Axis-aligned box from three (min, max) pairs."""
    return cq.Workplane("XY").box(x[1] - x[0], y[1] - y[0], z[1] - z[0], centered=False).translate(
        (x[0], y[0], z[0]))


def hex_prism(af, y0, y1, x=0.0, z=0.0):
    """Regular hexagonal prism along Y with flats horizontal (Z = +-af/2) for clean horizontal printing."""
    r = (af / 2.0) / math.cos(math.pi / 6.0)
    pts = [(r * math.cos(math.radians(60 * i)), r * math.sin(math.radians(60 * i))) for i in range(6)]
    return cq.Workplane("XZ", origin=(x, y0, z)).polyline(pts).close().extrude(-(y1 - y0))


def d_shaft(y0, y1, clear=0.0, x=0.0, z=0.0):
    """3 mm N20 D-shaft along Y; flat faces +Z."""
    d = p.SHAFT_D + clear
    cut_z = z + p.SHAFT_FLAT + clear / 2.0 - p.SHAFT_D / 2.0
    keep = block((x - d, x + d), (y0 - 0.1, y1 + 0.1), (cut_z - 2 * d, cut_z))
    return cyl(d, y0, y1, x=x, z=z).intersect(keep)


def rot_y_ccw(shape, deg, cx=0.0, cz=0.0):
    """Rotate shape CCW in the XZ plane by deg around (cx, *, cz)."""
    return shape.rotate((cx, 0.0, cz), (cx, 1.0, cz), -deg)


def on_bed(shape):
    return shape.translate((0.0, 0.0, -shape.val().BoundingBox().zmin))


def _y_up(shape):       # -Y face on the print bed
    return on_bed(shape.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), 90.0))


def _y_down(shape):     # +Y face on the print bed
    return on_bed(shape.rotate((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), -90.0))


# --- Involute spur gear math & generator ----------------------------------------

def pitch_radius(z, m=p.GEAR_MODULE):
    return m * z / 2.0


def tip_radius(z, x_shift=0.0, m=p.GEAR_MODULE):
    return m * z / 2.0 + m * (1.0 + x_shift)


def root_radius(z, x_shift=0.0, m=p.GEAR_MODULE):
    return m * z / 2.0 - m * (1.25 - x_shift)


def mesh_phase_deg(z_a, z_b, a_xz, b_xz, a_deg=0.0):
    """CCW XZ angle (deg) for gear B at b_xz to mesh cleanly with gear A at a_xz rotated by a_deg."""
    beta = math.degrees(math.atan2(b_xz[1] - a_xz[1], b_xz[0] - a_xz[0]))
    return beta + 180.0 - 180.0 / z_b + (z_a / z_b) * (beta - a_deg)


def involute_wire(z, m=p.GEAR_MODULE, pa_deg=p.GEAR_PA_DEG, x_shift=0.0, backlash=p.GEAR_BACKLASH,
                  y_plane=0.0, tip_inset=0.0, flank_inset=0.0, n_pts=5):
    """Closed planar involute tooth-profile Wire in XZ at Y = y_plane. Tooth 0 is centred on +X."""
    alpha = math.radians(pa_deg)
    rp = m * z / 2.0
    rb = rp * math.cos(alpha)
    ra = rp + m * (1.0 + x_shift) - tip_inset
    rf = rp - m * (1.25 - x_shift)
    sp = m * (math.pi / 2.0 + 2.0 * x_shift * math.tan(alpha)) - backlash / 2.0 - 2.0 * flank_inset
    inv_a = math.tan(alpha) - alpha
    psi_b = sp / (2.0 * rp) + inv_a
    pitch = 2.0 * math.pi / z

    r_start = max(rf, rb)
    flank_r = [r_start + (ra - r_start) * k / n_pts for k in range(n_pts + 1)]
    flank_dt = [
        psi_b if r <= rb else psi_b - (math.tan(phi := math.acos(min(1.0, rb / r))) - phi)
        for r in flank_r
    ]
    if flank_dt[-1] <= 0.002:
        raise ValueError(f"Pointed tooth for z={z}, x_shift={x_shift}, tip_inset={tip_inset}")

    tooth_rel = [(rf, -pitch / 2.0)]
    if rf < rb:
        tooth_rel.append((rf, -psi_b))
    for r, dt in zip(flank_r, flank_dt):
        tooth_rel.append((r, -dt))
    tooth_rel.append((ra, 0.0))
    for r, dt in zip(reversed(flank_r), reversed(flank_dt)):
        tooth_rel.append((r, dt))
    if rf < rb:
        tooth_rel.append((rf, psi_b))

    vecs = []
    for i in range(z):
        c = i * pitch
        for r, dt in tooth_rel:
            ang = c + dt
            vecs.append(cq.Vector(r * math.cos(ang), y_plane, r * math.sin(ang)))
    return cq.Wire.makePolygon(vecs, close=True)


def spur_gear(z, m=p.GEAR_MODULE, pa_deg=p.GEAR_PA_DEG, face_w=p.GEAR_FACE_W, x_shift=0.0,
              backlash=p.GEAR_BACKLASH, y0=0.0, chamfer_bottom=p.GEAR_ELEPHANT_CHAMFER,
              chamfer_top=0.0, n_pts=5):
    """Valid single-solid involute spur gear along +Y from y0 to y0 + face_w.

    chamfer_bottom bevels the y0 face (elephant's-foot relief when y0 lies on the bed);
    chamfer_top bevels the y0 + face_w face.
    """
    y1 = y0 + face_w
    ya = y0 + chamfer_bottom
    yb = y1 - chamfer_top
    if yb <= ya:
        raise ValueError(f"Gear face_w={face_w} too thin for chamfers {chamfer_bottom}, {chamfer_top}")

    w_a = involute_wire(z, m, pa_deg, x_shift, backlash, ya, n_pts=n_pts)
    face_a = cq.Face.makeFromWires(w_a)
    parts = [cq.Solid.extrudeLinear(face_a, cq.Vector(0.0, yb - ya, 0.0))]

    if chamfer_bottom > 0.0:
        w_bot = involute_wire(z, m, pa_deg, x_shift, backlash, y0,
                              tip_inset=chamfer_bottom, flank_inset=chamfer_bottom, n_pts=n_pts)
        parts.append(cq.Solid.makeLoft([w_bot, w_a], ruled=True))
    if chamfer_top > 0.0:
        w_b = involute_wire(z, m, pa_deg, x_shift, backlash, yb, n_pts=n_pts)
        w_top = involute_wire(z, m, pa_deg, x_shift, backlash, y1,
                              tip_inset=chamfer_top, flank_inset=chamfer_top, n_pts=n_pts)
        parts.append(cq.Solid.makeLoft([w_b, w_top], ruled=True))

    solid = parts[0] if len(parts) == 1 else parts[0].fuse(*parts[1:]).clean()
    return cq.Workplane(obj=solid)


# --- Gearbox gears & mesh test coupon -------------------------------------------

def gear_stage1_drive(z=None, x_shift=None):
    """Stage 1 driving gear on the N20 motor D-shaft (Y = -1.55..+5.45 + hub to +6.20)."""
    z = p.GEAR_Z_DRIVE if z is None else z
    x_shift = p.GEAR_X_DRIVE if x_shift is None else x_shift
    y0, y1 = p.STAGE1_Y
    gear = spur_gear(z, face_w=y1 - y0, x_shift=x_shift, y0=y0,
                     chamfer_bottom=p.GEAR_ELEPHANT_CHAMFER, chamfer_top=0.2)
    hub = cyl(STAGE1_HUB_OD, y1 - 0.5, STAGE1_HUB_Y1)
    body = gear.union(hub)
    return body.cut(d_shaft(y0 - 0.5, STAGE1_HUB_Y1 + 0.5, clear=D_SHAFT_CLEAR))


def compound_laygear(z_driven=None, z_drive=None, x_driven=None, x_drive=None):
    """Unitized intermediate cluster: Stage 1 driven pinion + Stage 2 driving gear.

    Prints +Y (big gear) face down with zero overhangs: the small pinion rises directly
    out of the big gear across the Y = 5.45..6.70 bridge zone.
    """
    z_driven = p.GEAR_Z_DRIVEN if z_driven is None else z_driven
    z_drive = p.GEAR_Z_DRIVE if z_drive is None else z_drive
    x_driven = p.GEAR_X_DRIVEN if x_driven is None else x_driven
    x_drive = p.GEAR_X_DRIVE if x_drive is None else x_drive

    s1_y0, _ = p.STAGE1_Y
    s2_y0, s2_y1 = p.STAGE2_Y
    big = spur_gear(z_drive, face_w=s2_y1 - s2_y0, x_shift=x_drive, y0=s2_y0,
                    chamfer_bottom=0.2, chamfer_top=p.GEAR_ELEPHANT_CHAMFER)
    # Pinion spans STAGE1_Y (-1.55..5.45) and continues smoothly to s2_y0 + 0.3 for zero-overhang fusion.
    small = spur_gear(z_driven, face_w=(s2_y0 + 0.3) - s1_y0, x_shift=x_driven, y0=s1_y0,
                      chamfer_bottom=0.25, chamfer_top=0.0)
    body = big.union(small)
    return body.cut(cyl(p.LAYSHAFT_BORE_D, s1_y0 - 1.0, s2_y1 + 1.0))


def gear_stage2_output(z=None, x_shift=None):
    """Stage 2 output pinion on the rear axle with integral 12 mm OD spool & 7.30 AF hex socket."""
    z = p.GEAR_Z_DRIVEN if z is None else z
    x_shift = p.GEAR_X_DRIVEN if x_shift is None else x_shift
    y0, y1 = p.STAGE2_Y
    sp0, sp1 = p.REAR_SPOOL_Y
    r_spool = p.REAR_SPOOL_OD / 2.0
    c = p.GEAR_ELEPHANT_CHAMFER

    gear = spur_gear(z, face_w=y1 - y0, x_shift=x_shift, y0=y0,
                     chamfer_bottom=0.2, chamfer_top=0.2)
    # Inboard & outboard spool collars keep the gear root zone (y0..y1) pure involute even on 14T.
    inboard = (cq.Workplane("XY")
               .polyline([(0.0, sp0), (r_spool - c, sp0), (r_spool, sp0 + c),
                          (r_spool, y0 + 0.05), (0.0, y0 + 0.05)])
               .close().revolve(360, (0, 0, 0), (0, 1, 0)))
    outboard = (cq.Workplane("XY")
                .polyline([(0.0, y1 - 0.05), (r_spool, y1 - 0.05), (r_spool, sp1 - c),
                           (r_spool - c, sp1), (0.0, sp1)])
                .close().revolve(360, (0, 0, 0), (0, 1, 0)))
    core_d = min(p.REAR_SPOOL_OD, 2.0 * root_radius(z, x_shift) - 0.1)
    body = gear.union(inboard).union(outboard).union(cyl(core_d, sp0 + c, sp1 - c))
    hex_af = p.REAR_AXLE_HEX_AF + 2.0 * p.REAR_AXLE_HEX_CLEAR
    return body.cut(hex_prism(hex_af, sp0 - 1.0, sp1 + 1.0))


def coupon_gear_mesh(z_drive=None, z_driven=None, x_drive=None, x_driven=None):
    """Single-solid test print: 24.0 mm exact-CD pin plate + two snap-off test gears."""
    z_drive = p.GEAR_Z_DRIVE if z_drive is None else z_drive
    z_driven = p.GEAR_Z_DRIVEN if z_driven is None else z_driven
    x_drive = p.GEAR_X_DRIVE if x_drive is None else x_drive
    x_driven = p.GEAR_X_DRIVEN if x_driven is None else x_driven

    cd = p.GEAR_CENTER_DIST
    # Build in native XZ (Y = 0 print bed) so all bottom faces are exact y = 0.0 before rotating to XY.
    plate = (cq.Workplane("XZ", origin=(-10.0, 0.0, -9.0))
             .rect(cd + 22.0, 18.0, centered=False).extrude(-COUPON_BASE_T)
             .edges("|Y").fillet(3.0))
    for px in (0.0, cd):
        pin = cyl(COUPON_PIN_D, COUPON_BASE_T - 0.5, COUPON_BASE_T + COUPON_PIN_H, x=px, z=0.0)
        pin = pin.faces(">Y").chamfer(0.4)
        plate = plate.union(pin)

    g1 = spur_gear(z_drive, face_w=COUPON_GEAR_W, x_shift=x_drive, y0=0.0,
                   chamfer_bottom=p.GEAR_ELEPHANT_CHAMFER, chamfer_top=0.2)
    g1 = g1.cut(cyl(p.LAYSHAFT_BORE_D, -1.0, COUPON_GEAR_W + 1.0)).translate((-2.0, 0.0, 30.0))

    g2 = spur_gear(z_driven, face_w=COUPON_GEAR_W, x_shift=x_driven, y0=0.0,
                   chamfer_bottom=p.GEAR_ELEPHANT_CHAMFER, chamfer_top=0.2)
    g2 = g2.cut(cyl(p.LAYSHAFT_BORE_D, -1.0, COUPON_GEAR_W + 1.0)).translate((cd + 3.0, 0.0, 26.0))

    b1 = block((-2.6, -1.4), (0.0, 0.6), (7.0, 30.0 - root_radius(z_drive, x_drive) + 1.5))
    b2 = block((cd + 2.4, cd + 3.6), (0.0, 0.6), (7.0, 26.0 - root_radius(z_driven, x_driven) + 1.5))
    return _y_up(plate.union(b1).union(b2).union(g1).union(g2))


# Convenience aliases
gear_cluster = compound_laygear
coupon_gear = coupon_gear_mesh

# --- Print data -----------------------------------------------------------------

PRINTED = {
    "gear_stage1_drive": gear_stage1_drive,
    "compound_laygear": compound_laygear,
    "gear_stage2_output": gear_stage2_output,
    "coupon_gear_mesh": coupon_gear_mesh,
}
PRINT_POSE = {
    "gear_stage1_drive": _y_up,
    "compound_laygear": _y_down,
    "gear_stage2_output": _y_up,
    "coupon_gear_mesh": on_bed,
}
MATERIAL = {n: ("PETG", "charcoal") for n in PRINTED}
QTY = {n: 1 for n in PRINTED}

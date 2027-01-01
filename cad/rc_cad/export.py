"""uv run python -m rc_cad.export  ->  build/*.stl, build/*.step, docs/img/*.png

Options: --images or --files to do only one half; --draft for quick, small renders.
"""
import argparse
import math
from pathlib import Path

import cadquery as cq
import numpy as np
import vtk
from vtk.util.numpy_support import numpy_to_vtk, vtk_to_numpy

from . import car, front_corner as fc, params as p, rear_drive as rd, suspension as sus

CAD = Path(__file__).resolve().parents[1]
BUILD, IMG = CAD / "build", CAD.parent / "docs" / "img"
RGB = {
    "white": (.90, .89, .865),
    "charcoal": (.25, .26, .285),
    "orange": (1.0, .43, .10),
    "black": (.12, .12, .125),
    "screw": (.10, .10, .11),
    "metal": (.66, .67, .69),
    "brass": (.78, .66, .34),
    "blue": (.13, .27, .47),
    "pcb": (.07, .20, .17),
    "module": (.13, .15, .20),
    "cell": (.24, .50, .36),
    "mid": (.46, .48, .52),
    "light": (.72, .73, .75),
    "gear1": (.18, .44, .74),       # Stage 1 motor drive gear (cobalt blue)
    "gear2": (1.0, .45, .11),       # Compound layshaft cluster (vivid orange)
    "gear3": (.18, .60, .48),       # Stage 2 output spool gear (emerald teal)
}
GLOSS = {"metal": 60, "brass": 55, "cell": 30, "screw": 50}
GEAR_TINT = {
    "gear_stage1_drive": "gear1",
    "compound_laygear": "gear2",
    "gear_stage2_output": "gear3",
    "n20_motor": "brass",
}
BACKDROP = (.955, .955, .960), (.875, .880, .890)       # top, bottom
SCALE = 2                                               # supersampling


# --- Rendering --------------------------------------------------------------------

_MESH = {}


def _polydata(shape, tol=0.02, ang=0.06):
    """Mesh with smooth normals. Kept, because most pictures show the same solids."""
    if id(shape) not in _MESH:
        _MESH[id(shape)] = shape, _mesh(shape, tol, ang)
    return _MESH[id(shape)][1]


def _mesh(shape, tol, ang):
    verts, tris = shape.val().tessellate(tol, ang)
    pd, pts = vtk.vtkPolyData(), vtk.vtkPoints()
    pts.SetData(numpy_to_vtk(np.array([(v.x, v.y, v.z) for v in verts], dtype=float), deep=1))
    cells = vtk.vtkCellArray()
    for t in tris:
        cells.InsertNextCell(3, t)
    pd.SetPoints(pts)
    pd.SetPolys(cells)
    clean = vtk.vtkCleanPolyData()
    clean.SetInputData(pd)
    clean.SetAbsoluteTolerance(1e-4)
    clean.ToleranceIsAbsoluteOn()
    nrm = vtk.vtkPolyDataNormals()
    nrm.SetInputConnection(clean.GetOutputPort())
    nrm.SetFeatureAngle(28)
    nrm.Update()
    return nrm.GetOutput()


def _actor(pd, colour):
    m = vtk.vtkPolyDataMapper()
    m.SetInputData(pd)
    m.ScalarVisibilityOff()
    a = vtk.vtkActor()
    a.SetMapper(m)
    q = a.GetProperty()
    q.SetColor(*RGB[colour])
    q.SetAmbient(.40)
    q.SetDiffuse(.66)
    q.SetSpecular(.30 if colour in GLOSS else .10)
    q.SetSpecularPower(GLOSS.get(colour, 18))
    return a


def _grab(win):
    f = vtk.vtkWindowToImageFilter()
    f.SetInput(win)
    f.ReadFrontBufferOff()
    f.Update()
    img = f.GetOutput()
    w, h, _ = img.GetDimensions()
    return vtk_to_numpy(img.GetPointData().GetScalars()).reshape(h, w, -1)[..., :3].astype(float)


def _window(ren, w, h):
    win = vtk.vtkRenderWindow()
    win.SetOffScreenRendering(1)
    win.SetMultiSamples(0)
    win.SetSize(w, h)
    win.AddRenderer(ren)
    return win


def _shadow(polys, bounds, ground):
    """Soft contact shadow on the ground: blurred plan views of what lies near it."""
    pad, n = 90.0, 512
    cx, cy = (bounds[0] + bounds[1]) / 2, (bounds[2] + bounds[3]) / 2
    half = max(bounds[1] - bounds[0], bounds[3] - bounds[2]) / 2 + pad
    f = np.fft.fftfreq(n)
    k2 = f[:, None] ** 2 + f[None, :] ** 2
    dark = np.zeros((n, n))
    for height, blur, weight in ((8, 5, .42), (45, 16, .26), (400, 34, .22)):      # mm, mm, strength
        ren = vtk.vtkRenderer()
        ren.SetBackground(0, 0, 0)
        cut = vtk.vtkPlane()
        cut.SetOrigin(0, 0, ground + height)
        cut.SetNormal(0, 0, -1)
        for pd in polys:
            if pd.GetBounds()[4] > ground + height:
                continue
            m = vtk.vtkPolyDataMapper()
            m.SetInputData(pd)
            m.ScalarVisibilityOff()
            m.AddClippingPlane(cut)
            a = vtk.vtkActor()
            a.SetMapper(m)
            a.GetProperty().SetColor(1, 1, 1)
            a.GetProperty().LightingOff()
            ren.AddActor(a)
        win = _window(ren, n, n)
        cam = ren.GetActiveCamera()
        cam.ParallelProjectionOn()
        cam.SetPosition(cx, cy, 1000)
        cam.SetFocalPoint(cx, cy, 0)
        cam.SetViewUp(0, 1, 0)
        cam.SetParallelScale(half)
        ren.ResetCameraClippingRange()
        win.Render()
        mask = _grab(win)[..., 0] / 255
        win.Finalize()
        sigma = blur * n / (2 * half)
        dark += weight * np.real(np.fft.ifft2(np.fft.fft2(mask) * np.exp(-2 * (math.pi * sigma) ** 2 * k2)))
    rgba = np.zeros((n, n, 4), np.uint8)
    rgba[..., :3] = (30, 32, 38)
    rgba[..., 3] = np.clip(dark, 0, 1) * 255
    img = vtk.vtkImageData()
    img.SetDimensions(n, n, 1)
    img.GetPointData().SetScalars(numpy_to_vtk(rgba.reshape(-1, 4), deep=1))
    tex = vtk.vtkTexture()
    tex.SetInputData(img)
    tex.InterpolateOn()
    pl = vtk.vtkPlaneSource()
    pl.SetOrigin(cx - half, cy - half, ground)
    pl.SetPoint1(cx + half, cy - half, ground)
    pl.SetPoint2(cx - half, cy + half, ground)
    m = vtk.vtkPolyDataMapper()
    m.SetInputConnection(pl.GetOutputPort())
    a = vtk.vtkActor()
    a.SetMapper(m)
    a.SetTexture(tex)
    a.GetProperty().LightingOff()
    a.ForceTranslucentOn()
    return a


def _lights(ren, eye, target):
    """Large soft key from above one side, cool fill from the other, rim light from behind."""
    ren.RemoveAllLights()
    ren.AutomaticLightCreationOff()
    d = np.array(eye, float) - target
    az = math.atan2(d[1], d[0])
    for da, el, power, tint in (
        (38, 58, .52, (1, .985, .96)),
        (-48, 24, .40, (.96, .98, 1)),
        (165, 40, .30, (1, 1, 1)),
        (0, 86, .20, (1, 1, 1)),
    ):
        a, e = az + math.radians(da), math.radians(el)
        lt = vtk.vtkLight()
        lt.SetLightTypeToSceneLight()
        lt.PositionalOff()
        lt.SetFocalPoint(*target)
        lt.SetPosition(
            target[0] + math.cos(e) * math.cos(a),
            target[1] + math.cos(e) * math.sin(a),
            target[2] + math.sin(e),
        )
        lt.SetIntensity(power)
        lt.SetColor(*tint)
        ren.AddLight(lt)


def render(items, path, view, size=(1600, 1000), fov=22.0, margin=1.08, ground=None, scale=SCALE):
    """items: [(colour, shape)]. view = (azimuth, elevation) in degrees; azimuth 0 looks at the nose.

    The camera distance and aim are solved so that every vertex stays inside the frame.
    """
    polys = [(c, _polydata(s)) for c, s in items]
    pts = np.vstack([vtk_to_numpy(q.GetPoints().GetData()) for _, q in polys])
    lo, hi = pts.min(0), pts.max(0)
    ren = vtk.vtkRenderer()
    ren.GradientBackgroundOn()
    ren.SetBackground2(*BACKDROP[0])
    ren.SetBackground(*BACKDROP[1])
    for c, q in polys:
        ren.AddActor(_actor(q, c))

    az, el = (math.radians(v) for v in view)
    back = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    up0 = np.array([0, 0, 1.0]) if abs(view[1]) < 88 else np.array([1.0, 0, 0])
    right = np.cross(up0, back)
    right /= np.linalg.norm(right)
    up = np.cross(back, right)
    ty = math.tan(math.radians(fov / 2)) / margin
    tx = ty * size[0] / size[1]
    u, v, w = pts @ right, pts @ up, pts @ back
    # Each side of the frame gives one bound; centre them, then back off until both pairs fit.
    a1, a0 = (u + tx * w).max(), (u - tx * w).min()
    b1, b0 = (v + ty * w).max(), (v - ty * w).min()
    dist = max((a1 - a0) / 2 / tx, (b1 - b0) / 2 / ty)
    aim = right * (a1 + a0) / 2 + up * (b1 + b0) / 2
    eye = aim + back * dist
    target = aim + back * ((w.max() + w.min()) / 2)
    if ground is not None:
        ren.AddActor(_shadow([q for _, q in polys], (lo[0], hi[0], lo[1], hi[1]), ground))
    _lights(ren, eye, target)
    cam = ren.GetActiveCamera()
    cam.SetPosition(*eye)
    cam.SetFocalPoint(*target)
    cam.SetViewUp(*up)
    cam.SetViewAngle(fov)
    ren.ResetCameraClippingRange()

    # Ambient occlusion gives gaps and joints depth.
    diag = float(np.linalg.norm(hi - lo))
    ao = vtk.vtkSSAOPass()
    ao.SetRadius(min(18.0, .06 * diag))
    ao.SetBias(max(.3, dist / 700))          # its position buffer is half precision, which bands without this
    ao.SetKernelSize(128)
    ao.BlurOn()
    ao.SetDelegatePass(vtk.vtkRenderStepsPass())
    ren.SetPass(ao)
    win = _window(ren, size[0] * scale, size[1] * scale)
    win.Render()
    img = _grab(win)
    win.Finalize()
    img = img.reshape(size[1], scale, size[0], scale, 3).mean((1, 3))
    out = vtk.vtkImageData()
    out.SetDimensions(size[0], size[1], 1)
    out.GetPointData().SetScalars(numpy_to_vtk(np.clip(img + .5, 0, 255).astype(np.uint8).reshape(-1, 3), deep=1))
    wr = vtk.vtkPNGWriter()
    wr.SetFileName(str(path))
    wr.SetInputData(out)
    wr.Write()


# --- Pictures -----------------------------------------------------------------------

def _colours(items, tint=None):
    tint = tint or {}
    return [(tint.get(car.base(n), c), s) for n, c, s in items]


def _front_corner_items():
    """Front 6804 free-wheel corner with its C-hub and wheel screws, in the corner frame."""
    skip = {"bench_fork", "coupon_bearing"}
    out = [
        (n, "metal" if n == "bearing_6804" else fc.MATERIAL[n][1], s)
        for n, s in fc.parts().items()
        if n not in skip
    ]
    out.append(("c_hub", "charcoal", sus.c_hub()))
    out += [(n, "screw", s) for n, s in car._front_wheel_screws()]
    return out


def _front_corner_section():
    """Cutaway at x = 0 showing the 6804 (20x32x7) ball bearing, 20 mm spindle, spindle cap, and rim."""
    half = cq.Workplane("XY").box(200, 200, 200).translate((-100, 0, 0))
    tint = {
        "bearing_6804": "metal",
        "front_upright": "charcoal",
        "spindle_cap": "blue",
        "front_rim": "light",
        "front_hub_cap": "mid",
        "c_hub": "mid",
    }
    out = []
    for n, c, s in _front_corner_items():
        cut = s.intersect(half)
        if cut.solids().size() > 0:
            out.append((tint.get(n, c), cut))
    return out


def _rear_gearbox_items():
    """Complete rear live-axle gearbox assembly in the rear frame (used for rear_gearbox.step)."""
    items = [
        (n, GEAR_TINT.get(car.base(n), c), s)
        for n, c, s in rd.rear_axle_parts(0.0, 0.0)
    ]
    items += [(n, "screw", s) for n, s in rd.rear_screws(0.0)]
    return items


def _gearbox_open_items():
    """Close-up of the rear live-axle gearbox with cover off: N20 motor, 3 gear stages, half-shafts & sleeves."""
    keep = {
        "n20_motor",
        "rear_gearbox_body",
        "gear_stage1_drive",
        "compound_laygear",
        "gear_stage2_output",
        "rear_half_shaft_left",
        "rear_half_shaft_right",
        "rear_axle_sleeve",
        "rear_bushing",
        "rear_axle_clip",
    }
    tint = {
        **GEAR_TINT,
        "rear_gearbox_body": "charcoal",
        "rear_half_shaft_left": "light",
        "rear_half_shaft_right": "light",
        "rear_axle_sleeve": "metal",
        "rear_bushing": "mid",
    }
    return [
        (tint.get(car.base(n), c), s)
        for n, c, s in rd.rear_axle_parts(0.0, 0.0)
        if car.base(n) in keep
    ]


def _gearbox_section_items():
    """Aligned 3-shaft cross-section through rear axle (O), layshaft (L), and motor shaft (M)."""
    lx, lz = p.LAYSHAFT_XZ
    mx, mz = p.MOTOR_SHAFT_XZ
    keep_zone = (
        cq.Workplane("XZ")
        .polyline([(-200.0, -200.0), (0.0, -200.0), (0.0, 0.0), (lx, lz), (mx, mz), (mx, 200.0), (-200.0, 200.0)])
        .close()
        .extrude(400.0, both=True)
    )
    skip = {"rear_rim", "rear_hub_washer"}
    tint = {
        **GEAR_TINT,
        "rear_gearbox_body": "charcoal",
        "rear_gearbox_cover": "mid",
        "rear_trailing_arm_left": "charcoal",
        "rear_trailing_arm_right": "charcoal",
        "rear_half_shaft_left": "light",
        "rear_half_shaft_right": "light",
        "rear_axle_sleeve": "metal",
        "rear_bushing": "blue",
        "rear_axle_clip": "orange",
    }
    source = [
        (n, c, s) for n, c, s in rd.rear_axle_parts(0.0, 0.0) if car.base(n) not in skip
    ] + [
        (n, "screw", s) for n, s in rd.rear_screws(0.0)
        if car.base(n) in ("screw_M3x30_layshaft", "screw_M3x20_flange0", "screw_M3x20_flange1")
    ]
    out = []
    for n, c, s in source:
        cut = s.intersect(keep_zone)
        if cut.solids().size() > 0:
            out.append((tint.get(car.base(n), c), cut))
    return out


def _shock_items():
    """One shock at rest, one cut open, and its three parts."""
    droop, rest = p.SHOCK_LEN_DROOP, p.SHOCK_LEN_STATIC
    closing = round(droop - rest + p.SPRING_PRELOAD, 3)
    rod, tube = sus.shock_rod(), sus.shock_tube().translate((0, 0, rest - droop))
    spring = sus.shock_spring(closing=closing)
    half = cq.Workplane("XY").box(60, 60, 300).translate((30, 0, 0))
    out = []
    for i, cutter in enumerate((None, half)):
        for c, s in (("charcoal", rod), ("charcoal", tube), ("orange", spring)):
            s = s.cut(cutter) if cutter else s
            out.append((c, s.translate((0, 34 * i, 0))))
    for i, (c, s) in enumerate((("charcoal", rod), ("orange", sus.shock_spring()), ("charcoal", sus.shock_tube()))):
        s = s.translate((0, 80 + 26 * i, 0))
        out.append((c, s.translate((0, 0, -4.8 - s.val().BoundingBox().zmin))))
    return out


def images(names=None, scale=SCALE):
    """Write the requested pictures, or all of them."""
    g = p.GROUND_Z
    cache = {}

    def full(**kw):
        key = tuple(sorted(kw.items()))
        if key not in cache:
            cache[key] = car.build(**kw)
        return cache[key]

    def exploded():
        out = []
        for n, c, s in full():
            d = car.explode(n)
            if d is not None:
                out.append((GEAR_TINT.get(car.base(n), c), s.translate(d)))
        return out

    jobs = {
        "car_hero": lambda f: render(_colours(full(rack=-5.0)), f, (38, 20), ground=g, scale=scale),
        "car_low": lambda f: render(_colours(full(rack=-5.0)), f, (32, 6), fov=18, ground=g, scale=scale),
        "car_rear": lambda f: render(_colours(full()), f, (142, 24), ground=g, scale=scale),
        "car_side": lambda f: render(_colours(full()), f, (90, 3), (1600, 760), fov=12, ground=g, scale=scale),
        "car_top": lambda f: render(_colours(full()), f, (180, 90), (1600, 1200), fov=12, ground=g, scale=scale),
        "car_open": lambda f: render(
            _colours(full(shell=False, gearbox_cover=False), GEAR_TINT), f, (128, 38), ground=g, scale=scale
        ),
        "car_exploded": lambda f: render(exploded(), f, (48, 24), (1600, 1150), scale=scale),
        "front_corner_section": lambda f: render(_front_corner_section(), f, (0, 0), fov=10, scale=scale),
        "gearbox_open": lambda f: render(_gearbox_open_items(), f, (58, 22), (1600, 1000), fov=18, scale=scale),
        "gearbox_section": lambda f: render(
            _gearbox_section_items(), f, (0, 6), (1600, 820), fov=12, scale=scale
        ),
        "shock": lambda f: render(_shock_items(), f, (14, 10), (1600, 800), fov=10, scale=scale),
    }
    IMG.mkdir(parents=True, exist_ok=True)
    for n in names or jobs:
        jobs[n](IMG / f"{n}.png")
        print("image", n, flush=True)


# --- Files ----------------------------------------------------------------------------

def _assembly(items, path):
    asm = cq.Assembly()
    for n, c, s in items:
        asm.add(s, name=n.replace("/", "_"), color=cq.Color(*RGB[c]))
    asm.export(str(path))


def files():
    """One STL per part, already in its print orientation, and STEP files of the assemblies."""
    BUILD.mkdir(exist_ok=True)
    for n, make in car.PRINTED.items():
        cq.exporters.export(
            car.PRINT_POSE[n](make()),
            str(BUILD / f"{n}.stl"),
            tolerance=0.03,
            angularTolerance=0.1,
        )
    _assembly(_front_corner_items(), BUILD / "front_corner.step")
    _assembly(_rear_gearbox_items(), BUILD / "rear_gearbox.step")
    _assembly(car.build(), BUILD / "car.step")
    total = 0.0
    print(f"{'part':25}{'qty':>4}{'g each':>9}{'g total':>9}")
    for n, q, each, both in car.mass_table():
        total += both
        print(f"{n:25}{q:4}{each:9.1f}{both:9.1f}")
    s, b = car.screw_mass(), sum(car.BOUGHT_G.values())
    print(f"printed {total:.0f} g + screws {s:.0f} g + bought {b:.0f} g = {total + s + b:.0f} g (estimate)")


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--images", nargs="*", metavar="NAME", help="only write pictures, optionally only these")
    ap.add_argument("--files", action="store_true", help="only write STL and STEP")
    ap.add_argument("--draft", action="store_true", help="no supersampling")
    a = ap.parse_args()
    if a.images is None:
        files()
    if not a.files:
        images(a.images, 1 if a.draft else SCALE)


if __name__ == "__main__":
    main()

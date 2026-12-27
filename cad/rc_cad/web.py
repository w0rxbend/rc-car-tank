"""Data for the 3D viewer: uv run python -m rc_cad.web  ->  viewer/model.js

Each part is meshed once. The real assembly code then runs with small probes in place of the solids,
over a grid of suspension and steering positions, which gives the exact placement of every part
(front double-wishbone steering + rear live-axle trailing arm) without tessellating it again.
"""
import base64
import json
from pathlib import Path

import cadquery as cq
import numpy as np

from . import car, chassis, front_corner as fc, params as p, rear_drive as rd, suspension as sus
from .export import GEAR_TINT, RGB

OUT = Path(__file__).resolve().parents[2] / "viewer" / "model.js"
BUMPS = np.linspace(-7, 14, 7)
RACKS = np.linspace(-p.RACK_TRAVEL, p.RACK_TRAVEL, 9)
POINTS = np.array([(0, 0, 0), (10, 0, 0), (0, 10, 0), (0, 0, 10)], float)

FRONT_SPIN = ("tire", "front_rim", "front_hub_cap", "rim_ring")
REAR_AXLE_SPIN = (
    "tire",
    "rear_rim",
    "rear_hub_washer",
    "rim_ring",
    "rear_half_shaft_left",
    "rear_half_shaft_right",
    "rear_axle_sleeve",
    "gear_stage2_output",
)


def _probe(points=POINTS):
    """A wire whose vertices come back in the order in which they went in."""
    return cq.Workplane(
        obj=cq.Wire.assembleEdges([cq.Edge.makeLine(cq.Vector(*a), cq.Vector(*b)) for a, b in zip(points, points[1:])])
    )


def _matrix(shape):
    """4x4 local-to-car matrix read back from a placed probe."""
    seen = []
    for e in shape.val().Edges():
        for v in (e.startPoint(), e.endPoint()):
            q = np.array(v.toTuple())
            if not any(np.allclose(q, s, atol=1e-6) for s in seen):
                seen.append(q)
    o, x, y, z = seen
    m = np.eye(4)
    m[:3] = np.column_stack([(x - o) / 10, (y - o) / 10, (z - o) / 10, o])
    return m


def _screw_probe(length, axis, seat, at, *_, **__):
    s, ax = (-1 if axis[0] == "-" else 1), axis[-1]
    i = "xyz".index(ax)
    o = np.insert(np.array(at, float), i, seat)
    w = np.eye(3)[i] * s                       # head to tip
    u = np.eye(3)[(i + 1) % 3]
    v = np.cross(w, u)
    return _probe([o, o + 10 * u, o + 10 * v, o + 10 * w])


class _Probes:
    """Swap every solid in the assembly code for a probe, and put everything back afterwards."""

    def __init__(self, spring):
        self.spring = spring                  # (base z, length, rest closing) of the meshed shock_spring

    def __enter__(self):
        self.saved = (
            sus._part,
            rd._part,
            rd.n20_motor,
            rd._screw,
            car._screw,
            car._shared_part,
            dict(chassis.PRINTED),
            chassis.electronics,
        )
        z0, length, rest = self.spring

        def sus_part(fn, *args):
            pts = POINTS.copy()
            if fn.__name__ == "shock_spring":
                k = (length + rest - args[2]) / length
                pts[:, 2] = z0 + (pts[:, 2] - z0) * k
            return _probe(pts)

        sus._part = sus_part
        rd._part = lambda fn, *args: _probe()
        rd.n20_motor = lambda shaft_deg=0.0: _probe()
        rd._screw = _screw_probe
        car._screw = _screw_probe
        car._shared_part = lambda name: _probe()
        chassis.electronics = lambda: []
        for n in chassis.PRINTED:
            chassis.PRINTED[n] = _probe

    def __exit__(self, *_):
        (
            sus._part,
            rd._part,
            rd.n20_motor,
            rd._screw,
            car._screw,
            car._shared_part,
            saved,
            chassis.electronics,
        ) = self.saved
        chassis.PRINTED.update(saved)


def _mesh(shape):
    v, t = shape.val().tessellate(0.06, 0.22)
    return np.array([q.toTuple() for q in v], "<f4"), np.array(t, "<u4")


def _b64(a):
    return base64.b64encode(a.tobytes()).decode()


def _spin_spec(name, n, m):
    """Spin axis [x, y] or [x, y, z, ratio] in static car frame, before suspension/steering."""
    if name.startswith("front/"):
        if n in FRONT_SPIN or (n.startswith("screw") and "hub_cap" in n):
            side = 1 if m[1, 3] > 0 else -1
            return [round(p.FRONT_AXLE_X, 3), round(side * p.TRACK / 2, 3)]
        return None
    if name.startswith("rear/"):
        if n in REAR_AXLE_SPIN or (n.startswith("screw") and n.endswith("_wheel")):
            return [round(p.REAR_AXLE_X, 3), 0.0, 0.0, 1.0]
        if n == "compound_laygear":
            ratio = -p.GEAR_Z_DRIVEN / p.GEAR_Z_DRIVE
            return [
                round(p.REAR_AXLE_X + p.LAYSHAFT_XZ[0], 4),
                0.0,
                round(p.LAYSHAFT_XZ[1], 4),
                round(ratio, 6),
            ]
        if n == "gear_stage1_drive":
            ratio = (p.GEAR_Z_DRIVEN / p.GEAR_Z_DRIVE) ** 2
            return [
                round(p.REAR_AXLE_X + p.MOTOR_SHAFT_XZ[0], 4),
                0.0,
                round(p.MOTOR_SHAFT_XZ[1], 4),
                round(ratio, 6),
            ]
    return None


def main():
    real = car.build(0, 0)                     # fills sus._CACHE and rd._CACHE with the local solids
    spring_key, spring_solid = next((k, s) for k, s in sus._CACHE.items() if k[0] == "shock_spring")
    closing = spring_key[1][2]
    local = {k[0]: s for k, s in sus._CACHE.items()}
    local["shock_spring"] = spring_solid       # guarantee exact match with `closing`
    for k, s in rd._CACHE.items():
        local[k[1]] = s
    local["n20_motor"] = rd.n20_motor(0.0)
    b = spring_solid.val().BoundingBox()

    with _Probes((b.zmin, b.zlen, closing)):
        grid = {
            (i, j): {n: _matrix(s) for n, _, s in car.build(bump, rack)}
            for i, bump in enumerate(BUMPS)
            for j, rack in enumerate(RACKS)
        }
        rest = {n: _matrix(s) for n, _, s in car.build(0, 0)}

    meshes, order, instances, groups, tracks = {}, [], [], {}, []

    def mesh_id(key, make):
        if key not in meshes:
            meshes[key] = len(order)
            order.append(_mesh(make()))
        return meshes[key]

    err = 0.0
    solids = {n: s for n, _, s in real}
    for name, col, shape in real:
        n = car.base(name)
        key = n.removesuffix("_mirrored")
        col = GEAR_TINT.get(key, col)
        placed = name in rest
        if n.startswith("screw"):
            size = n.split("_")[1]
            ln = float(size.split("x")[1])
            mid = mesh_id(
                size,
                lambda ln=ln: fc.vcyl(car.M3_CORE, 0, 0, 0, ln).union(
                    fc.vcyl(p.M3_HEAD_D, 0, 0, -p.M3_HEAD_H, 0)
                ),
            )
        elif not placed:                       # electronics, already in the car frame
            mid = mesh_id(name, lambda s=shape: s)
        elif key in local:
            mid = mesh_id(key, lambda k=key: local[k])
        else:
            mid = mesh_id(key, chassis.PRINTED[key])
        m = rest.get(name, np.eye(4))
        # Check the probe placement against the real solid.
        v = order[mid][0]
        r = np.array([q.toTuple() for q in solids[name].val().tessellate(0.06, 0.22)[0]])
        w = v @ m[:3, :3].T + m[:3, 3]
        err = max(err, np.abs(w.min(0) - r.min(0)).max(), np.abs(w.max(0) - r.max(0)).max())

        g = -1
        if placed:
            inv = np.linalg.inv(m)
            t = np.array(
                [[(grid[i, j][name] @ inv)[:3] for j in range(len(RACKS))] for i in range(len(BUMPS))]
            )
            if np.abs(t - np.eye(4)[:3]).max() > 1e-4:
                sig = np.round(t, 3).tobytes()
                if sig not in groups:
                    groups[sig] = len(tracks)
                    tracks.append(t.astype("<f4"))
                g = groups[sig]
        spin = _spin_spec(name, n, m)
        info = {
            "n": name,
            "k": key,
            "c": col,
            "m": mid,
            "g": g,
            "a": [round(float(q), 5) for q in m[:3].flatten()],
            "s": spin,
            "e": car.explode(name),
        }
        if key in car.PRINTED:
            info |= {"mat": car.MATERIAL[key][0], "w": round(car.printed_mass(key), 1)}
        instances.append(info)

    data = {
        "rgb": RGB,
        "bumps": BUMPS.tolist(),
        "racks": RACKS.tolist(),
        "ground": p.GROUND_Z,
        "rearAxleX": p.REAR_AXLE_X,
        "gearPreset": p.GEAR_PRESET,
        "gearRatio": round(p.GEAR_RATIO, 2),
        "parts": instances,
        "tracks": _b64(np.array(tracks)),
        "meshes": [{"nv": len(v), "v": _b64(v), "t": _b64(t)} for v, t in order],
    }
    OUT.write_text("window.MODEL=" + json.dumps(data, separators=(",", ":")) + ";\n")
    tris = sum(len(t) for _, t in order)
    print(
        f"{len(instances)} parts, {len(order)} meshes, {tris} triangles, {len(tracks)} moving groups, "
        f"{OUT.stat().st_size / 1e6:.1f} MB, worst placement error {err:.3f} mm"
    )


if __name__ == "__main__":
    main()

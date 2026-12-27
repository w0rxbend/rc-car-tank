"""Stiffness of the TPU oval springs: small 2D finite-element model, linear, plane stress.

It only compares designs. The real modulus of a TPU filament, its creep and its damping must be measured with the coupons.
"""
import math
from functools import lru_cache

import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import spsolve

from . import params as p

E_TPU = 25.0            # MPa, assumed for 95A
NU = 0.45
CELL = 0.1              # mm, element size


def _outline(x, top, tip, x_line, x_end):
    """Height of the leaf outline over x: flat at the node, straight, then an arc round the tip (see suspension._oval)."""
    n = p.SPRING_NODE / 2
    s = x_end - x_line
    r = (s * s + tip * tip) / (2 * s)
    arc = np.sqrt(np.maximum(r * r - (x - x_end + r) ** 2, 0))
    line = top + (tip - top) * (x - n) / (x_line - n)
    return np.where(x < n, top, np.where(x < x_line, line, np.where(x < x_end, arc, -1)))


@lru_cache(None)
def oval_rate(gap, t, a, b, e=E_TPU):
    """N/mm of one oval of depth b. A quarter is enough: two planes of symmetry."""
    h, xt = gap / 2, a + t / 2
    nx, nz = math.ceil(xt / CELL), round((h + t) / CELL)
    dx, dz = CELL, (h + t) / nz
    x, z = np.meshgrid((np.arange(nx) + .5) * dx, (np.arange(nz) + .5) * dz, indexing="ij")
    solid = (z < _outline(x, h + t, min(h, .16) + t, xt - 1.5, xt)) & (
        z > _outline(x, h, min(h * .8, .4), xt - t - .4, xt - t))
    i, j = np.where(solid)
    k = e / (1 - NU ** 2)
    d = np.array([[k, k * NU, 0], [k * NU, k, 0], [0, 0, e / 2 / (1 + NU)]])
    ke = np.zeros((8, 8))
    for r in (-3 ** -.5, 3 ** -.5):
        for s in (-3 ** -.5, 3 ** -.5):
            nxd = np.array([-(1 - s), 1 - s, 1 + s, -(1 + s)]) / (2 * dx)
            nzd = np.array([-(1 - r), -(1 + r), 1 + r, 1 - r]) / (2 * dz)
            m = np.zeros((3, 8))
            m[0, ::2], m[1, 1::2], m[2, ::2], m[2, 1::2] = nxd, nzd, nzd, nxd
            ke += m.T @ d @ m * dx * dz / 4 * b
    row = nz + 1
    nodes = np.stack([i * row + j, (i + 1) * row + j, (i + 1) * row + j + 1, i * row + j + 1], 1)
    dof = np.stack([2 * nodes, 2 * nodes + 1], 2).reshape(len(nodes), 8)
    n = 2 * row * (nx + 1)
    full = sp.coo_matrix((np.tile(ke.ravel(), len(dof)), (np.repeat(dof, 8, 1).ravel(), np.tile(dof, (1, 8)).ravel())),
                         shape=(n, n)).tocsr()
    used = np.unique(nodes)
    ix, iz = used // row, used % row
    node_top = 2 * used[(iz == nz) & (ix * dx <= p.SPRING_NODE / 2 + 1e-9)] + 1
    held = np.unique(np.concatenate([2 * used[ix == 0], 2 * used[iz == 0] + 1, node_top]))
    free = np.setdiff1d(np.unique(dof), held)
    u = np.zeros(n)
    u[node_top] = -.5                           # the oval closes by 1 mm
    u[free] = spsolve(full[free][:, free], -(full[free] @ u))
    return float(-(full @ u)[node_top].sum() * 2)


def saver(t=p.SAVER_T, b=p.SAVER_H, e=E_TPU):
    """(rate N/mm, holding force N, force when solid N) of the servo saver, before any relaxation."""
    rate = 1 / sum(1 / oval_rate(g, t, p.SAVER_A, b, e) for g in p.SAVER_GAPS)
    return rate, rate * p.SAVER_PRELOAD, rate * sum(p.SAVER_GAPS)

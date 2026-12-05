"""Outils géométriques pour generate_model.py : lecture STL, test d'inclusion, boîtes.

Tout est en millimètres dans le repère du fichier lu, sauf mention contraire.
"""
from __future__ import annotations

import math
import struct
from pathlib import Path

import numpy as np


def load_stl(path) -> np.ndarray:
    """Triangles d'un STL binaire ou ASCII, tableau (n, 3, 3)."""
    data = Path(path).read_bytes()
    if len(data) >= 84:
        n = struct.unpack("<I", data[80:84])[0]
        if 84 + 50 * n == len(data):
            rec = np.frombuffer(data[84:84 + 50 * n],
                                dtype=np.dtype([("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")]))
            return rec["v"].reshape(-1, 3, 3).astype(float)
    # ASCII : lignes « vertex x y z »
    pts = [list(map(float, line.split()[1:4]))
           for line in data.decode("utf-8", errors="replace").splitlines()
           if line.strip().startswith("vertex")]
    if not pts or len(pts) % 3:
        raise ValueError(f"{path} : STL illisible")
    return np.array(pts, dtype=float).reshape(-1, 3, 3)


def rpy_matrix(rpy_deg):
    """Matrice de rotation (roulis X, tangage Y, lacet Z, convention SDF)."""
    r, p, y = (math.radians(a) for a in rpy_deg)
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


class Hull:
    """Maillage interrogé par rayons verticaux."""

    def __init__(self, tris: np.ndarray):
        a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
        den = (b[:, 1] - c[:, 1]) * (a[:, 0] - c[:, 0]) + (c[:, 0] - b[:, 0]) * (a[:, 1] - c[:, 1])
        self._ok = np.abs(den) > 1e-12
        self._den = np.where(self._ok, den, 1.0)
        self._a, self._b, self._c = a, b, c
        lo, hi = tris.min(axis=1), tris.max(axis=1)
        self._xmin, self._xmax, self._ymin, self._ymax = lo[:, 0], hi[:, 0], lo[:, 1], hi[:, 1]

    def z_hits(self, x, y):
        """Hauteurs où la verticale (x, y) traverse le maillage."""
        m = self._ok & (self._xmin <= x) & (x <= self._xmax) & (self._ymin <= y) & (y <= self._ymax)
        a, b, c, den = self._a[m], self._b[m], self._c[m], self._den[m]
        l1 = ((b[:, 1] - c[:, 1]) * (x - c[:, 0]) + (c[:, 0] - b[:, 0]) * (y - c[:, 1])) / den
        l2 = ((c[:, 1] - a[:, 1]) * (x - c[:, 0]) + (a[:, 0] - c[:, 0]) * (y - c[:, 1])) / den
        l3 = 1.0 - l1 - l2
        k = (l1 >= 0) & (l2 >= 0) & (l3 >= 0)
        z = l1[k] * a[k, 2] + l2[k] * b[k, 2] + l3[k] * c[k, 2]
        return np.unique(np.round(z, 3))


def box_touches_mesh(tris: np.ndarray, lo, hi) -> np.ndarray:
    """Triangles qui coupent la boîte [lo, hi] (test des axes séparateurs, exact)."""
    lo, hi = np.asarray(lo, float), np.asarray(hi, float)
    tmin, tmax = tris.min(axis=1), tris.max(axis=1)
    near = np.all((tmax >= lo) & (tmin <= hi), axis=1)       # axes de la boîte
    t = tris[near] - (lo + hi) / 2
    h = (hi - lo) / 2
    edges = [t[:, 1] - t[:, 0], t[:, 2] - t[:, 1], t[:, 0] - t[:, 2]]
    axes = [np.cross(edges[0], edges[1])]                     # normale du triangle
    for e in edges:
        for k in range(3):
            u = np.zeros(3)
            u[k] = 1.0
            axes.append(np.cross(np.broadcast_to(u, e.shape), e))
    hit = np.ones(len(t), dtype=bool)
    for a in axes:
        p = np.einsum("nij,nj->ni", t, a)                     # projections des 3 sommets
        r = np.abs(a) @ h
        hit &= ~((p.min(axis=1) > r) | (p.max(axis=1) < -r))
    return tris[near][hit]


def box_minus(a_lo, a_hi, b_lo, b_hi):
    """Boîte A privée de la boîte B : liste de boîtes (lo, hi) disjointes (au plus six)."""
    a_lo, a_hi = list(map(float, a_lo)), list(map(float, a_hi))
    if any(a_hi[i] <= b_lo[i] or a_lo[i] >= b_hi[i] for i in range(3)):
        return [(a_lo, a_hi)]
    pieces = []
    for ax in range(3):
        if a_lo[ax] < b_lo[ax]:
            hi = a_hi.copy()
            hi[ax] = b_lo[ax]
            pieces.append((a_lo.copy(), hi))
            a_lo[ax] = b_lo[ax]
        if a_hi[ax] > b_hi[ax]:
            lo = a_lo.copy()
            lo[ax] = b_hi[ax]
            pieces.append((lo, a_hi.copy()))
            a_hi[ax] = b_hi[ax]
    return pieces

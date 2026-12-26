"""Exact raycasts and clearances against the primitives of worlds.py (numpy only).

Used by the mock simulator, to score the scenarios, and as the reference for the sensors of Isaac Sim.
"""

import math

import numpy as np

from simconfig import rpy_matrix


def _slab(o, d, half):
    with np.errstate(divide='ignore', invalid='ignore'):
        t1, t2 = (-half - o) / d, (half - o) / d
    lo, hi = np.fmin(t1, t2), np.fmax(t1, t2)
    # A ray parallel to a slab is inside it for all t or for none
    parallel = np.abs(d) < 1e-12
    inside = np.abs(o) <= half
    lo = np.where(parallel, np.where(inside, -np.inf, np.inf), lo)
    hi = np.where(parallel, np.where(inside, np.inf, -np.inf), hi)
    return lo.max(-1), hi.min(-1)


def raycast(origins, directions, prims, floor=True, near=0.0, far=np.inf) -> np.ndarray:
    """Distance along each unit ray to the first surface, inf without a hit. Shapes [..., 3]."""
    d = np.asarray(directions, float)
    o = np.broadcast_to(np.asarray(origins, float), d.shape)
    best = np.full(d.shape[:-1], np.inf)

    def keep(t_in, t_out):
        t = np.where(t_in > near, t_in, t_out)          # from inside: the exit
        best[...] = np.where((t_in <= t_out) & (t > near) & (t < best), t, best)

    if floor:
        with np.errstate(divide='ignore', invalid='ignore'):
            t = np.where(d[..., 2] < -1e-12, -o[..., 2] / d[..., 2], np.inf)
        best[...] = np.where((t > near) & (t < best), t, best)
    for p in prims:
        r = rpy_matrix(0, p.pitch, p.yaw)
        lo, ld = (o - np.array(p.center)) @ r, d @ r
        if p.kind == 'box':
            keep(*_slab(lo, ld, np.array(p.size) / 2))
        else:                                            # upright cylinder: size = (d, d, h)
            zi, zo = _slab(lo[..., 2:], ld[..., 2:], np.array([p.size[2] / 2]))
            a = (ld[..., :2] ** 2).sum(-1)
            b = (lo[..., :2] * ld[..., :2]).sum(-1)
            c = (lo[..., :2] ** 2).sum(-1) - (p.size[0] / 2) ** 2
            disc = b * b - a * c
            with np.errstate(divide='ignore', invalid='ignore'):
                s = np.sqrt(np.maximum(disc, 0))
                ci, co = (-b - s) / a, (-b + s) / a
            vertical = a < 1e-12
            ci = np.where(vertical, np.where(c <= 0, -np.inf, np.inf), np.where(disc < 0, np.inf, ci))
            co = np.where(vertical, np.where(c <= 0, np.inf, -np.inf), np.where(disc < 0, -np.inf, co))
            keep(np.maximum(zi, ci), np.minimum(zo, co))
    return np.where(best < far, best, np.inf)


def _outline(length, width, step=0.005):
    x, y = length / 2, width / 2
    xs = np.linspace(-x, x, max(2, int(length / step) + 1))
    ys = np.linspace(-y, y, max(2, int(width / step) + 1))
    return np.concatenate([np.c_[xs, np.full_like(xs, y)], np.c_[xs, np.full_like(xs, -y)],
                           np.c_[np.full_like(ys, x), ys], np.c_[np.full_like(ys, -x), ys]])


def _signed_rect(p, half):
    q = np.abs(p) - half
    return np.linalg.norm(np.maximum(q, 0), axis=-1) + np.minimum(q.max(-1), 0)


def clearance(x, y, yaw, prims, footprint=(0.290, 0.190), height=0.1625, ground=0.01) -> tuple:
    """(distance, prim name) from the robot's outline to the nearest thing it can hit; <= 0 is contact.

    Only what reaches into the robot's height counts: a table top above it does not.
    """
    c, s = math.cos(yaw), math.sin(yaw)
    rot = np.array([[c, -s], [s, c]])
    half = np.array(footprint) / 2
    outline = _outline(*footprint)
    world = outline @ rot.T + (x, y)
    best = (math.inf, None)
    for p in prims:
        if p.ramp or p.bottom() >= height or p.top() <= ground:
            continue
        rel = np.array(p.center[:2]) - (x, y)
        if p.kind == 'cylinder':
            dist = float(_signed_rect(rel @ rot, half) - p.size[0] / 2)
        else:
            pc, ps = math.cos(p.yaw), math.sin(p.yaw)
            pr = np.array([[pc, -ps], [ps, pc]])
            ph = np.array(p.size[:2]) / 2
            corners = np.array([[1, 1], [1, -1], [-1, 1], [-1, -1]]) * ph @ pr.T + p.center[:2]
            dist = float(min(_signed_rect((world - p.center[:2]) @ pr, ph).min(),
                             _signed_rect((corners - (x, y)) @ rot, half).min()))
        if dist < best[0]:
            best = (dist, p.name)
    return best


def surface_distance(points, prims, z) -> np.ndarray:
    """Distance of 2D points to the nearest outline of the things that reach the height z."""
    best = np.full(len(points), np.inf)
    for p in prims:
        if p.ramp or p.bottom() > z or p.top() < z:
            continue
        rel = points - np.array(p.center[:2])
        if p.kind == 'cylinder':
            dist = np.linalg.norm(rel, axis=-1) - p.size[0] / 2
        else:
            c, s = math.cos(p.yaw), math.sin(p.yaw)
            dist = _signed_rect(rel @ np.array([[c, -s], [s, c]]), np.array(p.size[:2]) / 2)
        best = np.minimum(best, np.abs(dist))
    return best

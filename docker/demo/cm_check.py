"""Controllability margin (CM) from the paper's equations, without the authors' code.

The reachable set of [thrust, roll, pitch, yaw] is a zonotope. The CM is the distance from the hover wrench
g = (n m g0, 0, 0, 0) to its boundary, negative outside (eq. (8) of the paper).
"""
from itertools import combinations

import numpy as np
from scipy.optimize import linprog, lsq_linear
from scipy.spatial import ConvexHull

G0 = 9.8  # m/s^2
PITCH = 0.53  # m between units
ARM = 0.16975  # m
K_YAW = 0.1  # m
T_MAX = 5.125  # N per rotor
MASS = 0.925  # kg per unit
SPIN = (1, -1, 1, -1)


def wrench_matrix(cells, health, pitch=PITCH, centre=None):
    """Columns for the working rotors; health[i] holds four 0/1 values for rotors at 45, 135, 225, 315 deg.

    The moments are taken about the centre of mass, or about another point given in cells.
    """
    pos = np.asarray(cells, float) * pitch
    pos = pos - (pos.mean(axis=0) if centre is None else np.asarray(centre, float) * pitch)
    cols = []
    for (x, y), working in zip(pos, health):
        for k in range(4):
            if working[k]:
                ang = np.pi / 4 + k * np.pi / 2
                cols.append([1.0, -(y + ARM * np.sin(ang)), x + ARM * np.cos(ang), SPIN[k] * K_YAW])
    return np.array(cols).T


def hover(n_units, mass=MASS):
    return np.array([n_units * mass * G0, 0.0, 0.0, 0.0])


def facet_margin(mat, g):
    """Smallest signed distance to the planes of the facets. Exact inside; a lower bound in size outside."""
    best = np.inf
    centre = mat.sum(axis=1) * T_MAX / 2
    for trip in combinations(range(mat.shape[1]), 3):
        sub = mat[:, trip]
        normal = np.array([(-1) ** i * np.linalg.det(np.delete(sub, i, axis=0)) for i in range(4)])
        size = np.linalg.norm(normal)
        if size < 1e-9:  # the three rotors span no plane
            continue
        normal /= size
        best = min(best, np.abs(normal @ mat).sum() * T_MAX / 2 - abs(normal @ (centre - g)))
    return best


def hull_margin(mat, g):
    """Same distance from a convex hull, built by adding one rotor at a time."""
    pts = np.zeros((1, 4))
    for i, col in enumerate(mat.T):
        pts = np.vstack([pts, pts + T_MAX * col])
        if i >= 5:
            pts = pts[ConvexHull(pts).vertices]
    return float(-(ConvexHull(pts).equations @ np.append(g, 1.0)).max())


def outside_distance(mat, g):
    """Distance from g to the reachable set (0 when g is inside)."""
    fit = lsq_linear(mat, g, bounds=(0, T_MAX), tol=1e-13)
    return float(np.linalg.norm(mat @ fit.x - g))


def controllable(mat, g):
    """Linear program: is hover possible with every working rotor strictly inside its limits?"""
    m = mat.shape[1]
    if np.linalg.matrix_rank(mat, tol=1e-9) < 4:
        return False
    eye, one = np.eye(m), np.ones((m, 1))
    res = linprog(np.append(np.zeros(m), -1.0),
                  A_ub=np.vstack([np.hstack([-eye, one]), np.hstack([eye, one])]),
                  b_ub=np.append(np.zeros(m), np.full(m, T_MAX)),
                  A_eq=np.hstack([mat, np.zeros((4, 1))]), b_eq=g,
                  bounds=[(None, None)] * (m + 1), method="highs")
    return bool(res.status == 0 and -res.fun > 1e-9)


def margin(cells, health, mass=MASS, pitch=PITCH):
    """Signed CM: facets when hover is possible, otherwise minus the distance to the reachable set."""
    mat, g = wrench_matrix(cells, health, pitch), hover(len(cells), mass)
    if controllable(mat, g):
        return facet_margin(mat, g)
    return -outside_distance(mat, g)

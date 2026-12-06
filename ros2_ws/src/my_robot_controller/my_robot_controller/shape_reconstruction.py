"""Guidewire shape reconstruction from EMT sensor poses (no ROS, no SciPy).

Follows the method in mandloips/shape_sensing_experiments (shape_sensing.py):
  - sensors ordered tip (S1) -> base (S3)
  - endpoint tangents t_i = sign_i * R(q_i) * axis  (axis = sensor +Z)
  - one cubic Bezier per segment: p1 = p0 + l1 t_i, p2 = p3 - l2 t_{i+1}
  - (l1, l2) chosen so the Bezier arc length equals the calibrated spacing,
    starting from l1 = l2 = L/3
  - the whole curve is resampled at equidistant arc length

Also holds the calibration file helpers shared by the calibration node, the
curve fitting node and the 2D camera annotator.
"""

import os
import time

import numpy as np

DEFAULT_CALIBRATION_FILE = os.path.expanduser('~/.ros/sarva/sensor_calibration.yaml')
AXES = {'x': np.array([1.0, 0.0, 0.0]), 'y': np.array([0.0, 1.0, 0.0]),
        'z': np.array([0.0, 0.0, 1.0])}


# ----------------------------------------------------------------------
# Rotations
# ----------------------------------------------------------------------

def quat_to_matrix(q_xyzw):
    x, y, z, w = [float(v) for v in q_xyzw]
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def markley_average(quats_xyzw):
    """Average quaternion (eigenvector of the largest eigenvalue of sum q q^T)."""
    Q = np.asarray(quats_xyzw, float)
    Q = Q / np.linalg.norm(Q, axis=1, keepdims=True)
    w, v = np.linalg.eigh(Q.T @ Q / len(Q))
    q = v[:, np.argmax(w)]
    return q if q[3] >= 0 else -q


# ----------------------------------------------------------------------
# Bezier segments
# ----------------------------------------------------------------------

_T100 = np.linspace(0.0, 1.0, 100)


def bezier(t, p0, p1, p2, p3):
    t = np.asarray(t, float)[:, None]
    s = 1.0 - t
    return s ** 3 * p0 + 3 * s ** 2 * t * p1 + 3 * s * t ** 2 * p2 + t ** 3 * p3


def bezier_length(p0, p1, p2, p3, t=_T100):
    pts = bezier(t, p0, p1, p2, p3)
    return float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum())


def solve_segment(p0, p3, t0, t1, length, x0=None, iters=40):
    """Find (l1, l2) in [0, length]^2 so the Bezier arc length == length.

    Minimum-norm Gauss-Newton from x0 (default L/3, L/3, as in the reference):
    converges to the solution closest to the start point. Returns
    (l1, l2, residual) with residual = arc length - length.
    """
    x = np.clip(np.array(x0 if x0 is not None else [length / 3.0] * 2, float),
                0.0, length)

    def arc(v):
        return bezier_length(p0, p0 + v[0] * t0, p3 - v[1] * t1, p3)

    h = 1e-6 * max(length, 1e-9)
    f = arc(x) - length
    for _ in range(iters):
        if abs(f) < 1e-7 * length:
            break
        g = np.array([(arc(x + [h, 0]) - arc(x - [h, 0])) / (2 * h),
                      (arc(x + [0, h]) - arc(x - [0, h])) / (2 * h)])
        gg = float(g @ g)
        if gg < 1e-18:
            break
        x_new = np.clip(x - f * g / gg, 0.0, length)
        f_new = arc(x_new) - length
        if abs(f_new) >= abs(f):          # bounded: stop if no progress
            x_half = np.clip(x - 0.5 * f * g / gg, 0.0, length)
            f_half = arc(x_half) - length
            if abs(f_half) >= abs(f):
                break
            x_new, f_new = x_half, f_half
        x, f = x_new, f_new
    return float(x[0]), float(x[1]), float(f)


def tangents_from_quats(quats_xyzw, axis='z', signs=None):
    a = AXES[axis]
    signs = signs if signs is not None else [1.0] * len(quats_xyzw)
    return [s * (quat_to_matrix(q) @ a) for q, s in zip(quats_xyzw, signs)]


def reconstruct(positions, tangents, spacings, n_points=300):
    """Piecewise-Bezier shape through ordered sensors (tip -> base).

    Returns dict: points (n_points x 3, equidistant), length, segments
    [{'l1','l2','residual','target'}], dense (the unresampled polyline).
    """
    positions = [np.asarray(p, float) for p in positions]
    tangents = [np.asarray(t, float) / max(np.linalg.norm(t), 1e-12) for t in tangents]
    dense, segments = [], []
    for i in range(len(positions) - 1):
        p0, p3, L = positions[i], positions[i + 1], float(spacings[i])
        l1, l2, res = solve_segment(p0, p3, tangents[i], tangents[i + 1], L)
        p1, p2 = p0 + l1 * tangents[i], p3 - l2 * tangents[i + 1]
        t = np.linspace(0.0, 1.0, 400)
        pts = bezier(t if i == 0 else t[1:], p0, p1, p2, p3)
        dense.append(pts)
        segments.append({'l1': l1, 'l2': l2, 'residual': res, 'target': L})
    dense = np.vstack(dense)
    cum = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(dense, axis=0), axis=1))])
    s = np.linspace(0.0, cum[-1], n_points)
    pts = np.stack([np.interp(s, cum, dense[:, d]) for d in range(3)], axis=1)
    return {'points': pts, 'length': float(cum[-1]), 'segments': segments, 'dense': dense}


# ----------------------------------------------------------------------
# Sensor order (tip -> middle -> base), as in the reference repo
# ----------------------------------------------------------------------

def order_tip_to_base(positions):
    """Indices [tip, middle, base] for 3 sensors where S1-S2 is the short gap.

    The two closest sensors are the tip and the middle; the third is the
    base; of the first two, the tip is the one farther from the base.
    """
    P = [np.asarray(p, float) for p in positions]
    if len(P) != 3:
        return list(range(len(P)))
    pairs = [(0, 1), (0, 2), (1, 2)]
    a, b = min(pairs, key=lambda ij: np.linalg.norm(P[ij[0]] - P[ij[1]]))
    base = ({0, 1, 2} - {a, b}).pop()
    tip, mid = (a, b) if np.linalg.norm(P[a] - P[base]) > np.linalg.norm(P[b] - P[base]) \
        else (b, a)
    return [tip, mid, base]


# ----------------------------------------------------------------------
# Calibration file
# ----------------------------------------------------------------------

def save_calibration(path, data):
    import yaml
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    data = dict(data, saved=time.strftime('%Y-%m-%d %H:%M:%S'))
    with open(path, 'w') as f:
        f.write('# SARVA EMT sensor calibration (written by sensor_calibration)\n'
                '# order: indices into /emts/trackers_pose for [tip S1, middle S2, base S3]\n'
                '# spacing_m: straight-wire distance S1->S2, S2->S3 (metres)\n')
        yaml.safe_dump(data, f, sort_keys=False)


def load_calibration(path):
    """Calibration dict, or None if the file doesn't exist."""
    import yaml
    path = os.path.expanduser(path)
    if not os.path.exists(path):
        return None
    with open(path) as f:
        d = yaml.safe_load(f) or {}
    n = len(d.get('order', []))
    if n < 2 or len(d.get('spacing_m', [])) != n - 1:
        raise ValueError(f'{path}: need order (n) and spacing_m (n-1)')
    d.setdefault('tangent_axis', 'z')
    d.setdefault('tangent_sign', [1.0] * n)
    return d

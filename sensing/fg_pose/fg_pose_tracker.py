#!/usr/bin/env python3
"""Track the NDI Planar Field Generator (FG) with a RealSense D405 + FoundationPose.

Pipeline
--------
1. Stream aligned RGB + depth from the RealSense.
2. On startup (or when you press 'r'), drag a box around the FG in the
   window and press ENTER/SPACE. Depth inside the box gives the first mask.
3. FoundationPose registers the FG CAD model ('planar fg.obj', metres) and
   then tracks it frame to frame.
4. The NDI measurement frame is derived from the CAD pose:
     - origin  = centre of the large face the camera sees
     - +Z      = into the FG (sensors in front of the FG have negative Z,
                 matching the raw Aurora data)
     - +X / +Y = in the face plane; chosen once at registration so that
                 +X points down and +Y left in the image (same convention
                 the old Tag 02 used). Pin it with --yaw-deg once verified.
5. Both poses (camera->FG CAD frame, camera->NDI frame) are sent as JSON lines
   over TCP to the ROS 2 node `fg_pose_receiver` (default localhost:65433).

Keys: r = re-select box and re-register, q / ESC = quit.

Run (in the 'foundationpose' conda env):
    python fg_pose_tracker.py
"""

import os
# Cap CPU worker threads before numpy/torch load: FoundationPose runs on the
# GPU, and spinning OpenMP/BLAS threads otherwise eat ~4 cores and make the
# desktop (RViz, this window) stutter.
for _v in ('OMP_NUM_THREADS', 'MKL_NUM_THREADS', 'OPENBLAS_NUM_THREADS'):
    os.environ.setdefault(_v, '2')

import argparse
import json
import socket
import sys
import time
from collections import deque

import cv2
import numpy as np
import pyrealsense2 as rs
import trimesh
from scipy.spatial.transform import Rotation

HERE = os.path.dirname(os.path.abspath(__file__))
FP_DIR = os.path.join(HERE, '..', 'FoundationPose')
sys.path.insert(0, FP_DIR)

import torch  # noqa: E402
torch.set_num_threads(2)
cv2.setNumThreads(2)
from estimater import (  # noqa: E402  (FoundationPose modules)
    FoundationPose, PoseRefinePredictor, ScorePredictor, dr,
    set_logging_format, set_seed)
from Utils import make_mesh_tensors, nvdiffrast_render  # noqa: E402

WIN = 'FG pose (FoundationPose)'


class PoseFilter:
    """One-Euro filter on a rigid pose (translation + rotation).

    Strong smoothing while the FG is still (cutoff = min_cutoff), relaxing as
    it moves (cutoff grows with filtered speed * beta), so jitter is removed
    without making real motion lag much.
    """

    def __init__(self, min_cutoff=0.5, beta_t=4.0, beta_r=1.0, d_cutoff=1.0):
        self.min_cutoff, self.beta_t, self.beta_r, self.d_cutoff = \
            min_cutoff, beta_t, beta_r, d_cutoff
        self.reset()

    def reset(self):
        self.T = None
        self.v_t = np.zeros(3)   # filtered linear velocity (m/s), vector so noise averages out
        self.v_r = np.zeros(3)   # filtered angular velocity (rad/s)
        self.t_prev = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * np.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, T_new, t_now):
        T_new = np.asarray(T_new, dtype=np.float64)
        if self.T is None:
            self.T, self.t_prev = T_new.copy(), t_now
            return self.T.copy()
        dt = max(t_now - self.t_prev, 1e-3)
        self.t_prev = t_now
        ad = self._alpha(self.d_cutoff, dt)

        # translation
        p_prev = self.T[:3, 3]
        dp = T_new[:3, 3] - p_prev
        self.v_t += ad * (dp / dt - self.v_t)
        a_t = self._alpha(self.min_cutoff + self.beta_t * np.linalg.norm(self.v_t), dt)
        p = p_prev + a_t * dp

        # rotation: move a fraction of the way along the geodesic
        w = Rotation.from_matrix(self.T[:3, :3].T @ T_new[:3, :3]).as_rotvec()
        self.v_r += ad * (w / dt - self.v_r)
        a_r = self._alpha(self.min_cutoff + self.beta_r * np.linalg.norm(self.v_r), dt)
        R = self.T[:3, :3] @ Rotation.from_rotvec(a_r * w).as_matrix()

        self.T = np.eye(4)
        self.T[:3, :3], self.T[:3, 3] = R, p
        return self.T.copy()


class Jitter:
    """Spread of a pose over the last N frames: position (mm) and rotation (deg)."""

    def __init__(self, n=30):
        self.buf = deque(maxlen=n)

    def add(self, T):
        self.buf.append(np.asarray(T, dtype=np.float64).copy())

    def stats(self):
        if len(self.buf) < 5:
            return None
        P = np.array([T[:3, 3] for T in self.buf])
        pos = np.sqrt(((P - P.mean(0)) ** 2).sum(1).mean()) * 1000
        R0 = self.buf[-1][:3, :3]
        ang = [np.linalg.norm(Rotation.from_matrix(R0.T @ T[:3, :3]).as_rotvec())
               for T in self.buf]
        return pos, np.degrees(np.sqrt(np.mean(np.square(ang))))


def refine_front_face(T0, depth, K, face_centre, face_normal_out, thin, bounds,
                      inset=0.75, band=0.003, iters=400, seed=0):
    """Correct the FG pose so its visible (front) face matches the depth plane.

    Fits a plane (RANSAC + least squares) to the depth points inside the
    projected front face (inset to stay off the edges), then rotates the pose
    about the face centre so the face normal matches, and moves it along the
    normal onto the plane. In-plane rotation and in-plane position are kept
    from FoundationPose (the face edges determine those well).
    Returns (T1, info) or (None, info) if the plane fit isn't usable.
    """
    R0, t0 = T0[:3, :3], T0[:3, 3]
    a, b = [i for i in range(3) if i != thin]
    lo, hi = bounds
    corners = []
    for sa, sb in ((lo[a], lo[b]), (hi[a], lo[b]), (hi[a], hi[b]), (lo[a], hi[b])):
        p = np.array(face_centre, float)
        p[a], p[b] = sa, sb
        corners.append(face_centre + inset * (p - face_centre))
    C = np.array(corners) @ R0.T + t0
    if np.any(C[:, 2] <= 0):
        return None, {'reason': 'face behind camera'}
    uv = np.round((C @ K.T)[:, :2] / C[:, 2:3]).astype(np.int32)
    mask = np.zeros(depth.shape, np.uint8)
    cv2.fillConvexPoly(mask, uv, 1)
    v, u = np.nonzero((mask > 0) & np.isfinite(depth) & (depth > 0.05))
    if len(u) < 200:
        return None, {'reason': f'only {len(u)} depth points on the face'}
    z = depth[v, u]
    pts = np.stack([(u - K[0, 2]) * z / K[0, 0], (v - K[1, 2]) * z / K[1, 1], z], 1)

    c0 = R0 @ face_centre + t0                   # current face centre (camera frame)
    n0 = R0 @ face_normal_out                    # current outward normal (to camera)
    pts = pts[np.abs((pts - c0) @ n0) < 0.03]    # near the current face (+-30 mm)
    if len(pts) < 200:
        return None, {'reason': 'too few points near the face'}

    rng = np.random.default_rng(seed)
    best = None
    for _ in range(iters):
        s = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-12:
            continue
        n /= np.linalg.norm(n)
        inl = np.abs((pts - s[0]) @ n) < band
        if best is None or inl.sum() > best.sum():
            best = inl
    P = pts[best]
    cm = P.mean(0)
    n_meas = np.linalg.svd(P - cm)[2][2]
    if n_meas @ n0 < 0:
        n_meas = -n_meas
    rms = float(np.sqrt((((P - cm) @ n_meas) ** 2).mean()))

    angle = float(np.arccos(np.clip(n0 @ n_meas, -1, 1)))
    axis = np.cross(n0, n_meas)
    Rc = Rotation.from_rotvec(axis / max(np.linalg.norm(axis), 1e-12) * angle).as_matrix() \
        if angle > 1e-9 else np.eye(3)
    R1 = Rc @ R0
    shift = float((c0 - cm) @ n_meas)            # + = model in front of the measured plane
    c1 = c0 - shift * n_meas                     # face centre moved onto the plane
    T1 = np.eye(4)
    T1[:3, :3], T1[:3, 3] = R1, c1 - R1 @ face_centre
    return T1, {'angle_deg': np.degrees(angle), 'shift_mm': shift * 1000,
                'inliers': int(best.sum()), 'points': int(len(pts)), 'rms_mm': rms * 1000}


def face_outline_points(face_centre, thin, bounds, radius=0.020, n=240):
    """3D points (CAD frame) along the front-face outline: a square with
    rounded corners (Aurora Planar 20-20: 200 x 200 mm, R20 corners)."""
    a, b = [i for i in range(3) if i != thin]
    lo, hi = bounds
    ca, cb = face_centre[a], face_centre[b]
    ha, hb = (hi[a] - lo[a]) / 2 - radius, (hi[b] - lo[b]) / 2 - radius
    pts = []
    per = 2 * (2 * ha + 2 * hb) + 2 * np.pi * radius
    for s in np.linspace(0, per, n, endpoint=False):
        # walk: bottom edge, corner, right edge, corner, top, corner, left, corner
        segs = [(2 * ha, 'e', (-ha, -hb - radius), (1, 0)),
                (np.pi * radius / 2, 'c', (ha, -hb), -np.pi / 2),
                (2 * hb, 'e', (ha + radius, -hb), (0, 1)),
                (np.pi * radius / 2, 'c', (ha, hb), 0.0),
                (2 * ha, 'e', (ha, hb + radius), (-1, 0)),
                (np.pi * radius / 2, 'c', (-ha, hb), np.pi / 2),
                (2 * hb, 'e', (-ha - radius, hb), (0, -1)),
                (np.pi * radius / 2, 'c', (-ha, -hb), np.pi)]
        for L, kind, p0, d in segs:
            if s <= L:
                if kind == 'e':
                    u, v = p0[0] + d[0] * s, p0[1] + d[1] * s
                else:
                    ang = d + s / radius
                    u, v = p0[0] + radius * np.cos(ang), p0[1] + radius * np.sin(ang)
                break
            s -= L
        q = np.array(face_centre, float)
        q[a], q[b] = ca + u, cb + v
        pts.append(q)
    return np.array(pts)


def refine_face_edges(T1, gray, K, renderer, face_centre, face_normal_out, thin, bounds,
                      trunc_px=8.0, max_deg=8.0, max_mm=20.0):
    """Refine the in-plane pose (rotation about the face normal + shift along
    the face) so the projected front-face outline and the model silhouette
    line up with edges in the camera image. The face plane (tilt + depth)
    from refine_front_face is kept fixed. Returns (T2, info) or (None, info).
    """
    H, W = gray.shape
    g = cv2.GaussianBlur(gray, (5, 5), 0)
    med = float(np.median(g))
    edges = cv2.Canny(g, max(10, int(0.66 * med)), min(255, int(1.33 * med) + 20))
    dt = cv2.distanceTransform((edges == 0).astype(np.uint8), cv2.DIST_L2, 3)
    outline = face_outline_points(face_centre, thin, bounds)

    R1, t1 = T1[:3, :3], T1[:3, 3]
    c1 = R1 @ face_centre + t1                    # face centre (camera)
    n1 = R1 @ face_normal_out
    a, b = [i for i in range(3) if i != thin]
    e1, e2 = R1[:, a], R1[:, b]                   # in-plane axes (camera)

    def pose(x):
        th, dx, dy = x
        Rn = Rotation.from_rotvec(n1 * th).as_matrix()
        T = np.eye(4)
        T[:3, :3] = Rn @ R1
        T[:3, 3] = Rn @ (t1 - c1) + c1 + dx * e1 + dy * e2
        return T

    def cost(x):
        T = pose(x)
        P = outline @ T[:3, :3].T + T[:3, 3]
        uv = (P @ K.T)[:, :2] / P[:, 2:3]
        _, depth_r = renderer.render(K, T, H, W)
        m = (depth_r > 0).astype(np.uint8)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        sil = np.vstack([c.reshape(-1, 2) for c in cnts]) if cnts else np.zeros((0, 2))
        sil = sil[::max(1, len(sil) // 300)]
        pts = np.vstack([uv, sil]) if len(sil) else uv
        ok = (pts[:, 0] >= 0) & (pts[:, 0] < W - 1) & (pts[:, 1] >= 0) & (pts[:, 1] < H - 1)
        if ok.mean() < 0.8:
            return 1e9
        d = dt[pts[ok, 1].astype(int), pts[ok, 0].astype(int)]
        return float(np.minimum(d, trunc_px).mean())

    x = np.zeros(3)
    c0 = best = cost(x)
    steps = np.array([np.radians(2.0), 0.006, 0.006])
    for _ in range(40):
        improved = False
        for i in range(3):
            for sgn in (1, -1):
                xn = x.copy()
                xn[i] += sgn * steps[i]
                cn = cost(xn)
                if cn < best - 1e-4:
                    x, best, improved = xn, cn, True
        if not improved:
            steps *= 0.5
            if steps[0] < np.radians(0.05) and steps[1] < 0.0003:
                break
    info = {'rot_deg': float(np.degrees(x[0])), 'shift_mm': (float(x[1] * 1000), float(x[2] * 1000)),
            'cost_before_px': c0, 'cost_after_px': best}
    if (abs(info['rot_deg']) > max_deg or np.hypot(*x[1:]) * 1000 > max_mm
            or best > 0.9 * c0):
        info['reason'] = ('no clear improvement' if best > 0.9 * c0 else 'correction too large')
        return None, info
    return pose(x), info


LOCK_FILE = os.path.expanduser('~/.ros/sarva/fg_pose_lock.json')


def check_pose(T, depth, K, renderer, near=0.010, gap=0.020):
    """Is the FG still where pose T says? Occlusion-aware.

    Renders the FG at T and compares each FG pixel with the measured depth:
      match   |measured - model| < near        (FG is there)
      front   measured < model - gap           (something in front: occlusion)
      behind  measured > model + gap           (empty where the FG should be)
    Returns a dict with the fractions and a verdict:
      'ok'         most visible pixels match
      'occluded'   too little of the FG visible to judge -> keep the pose
      'moved'      the visible part of the FG is not there anymore
    """
    H, W = depth.shape
    _, dr_ = renderer.render(K, T, H, W)
    model = (dr_ > 0).astype(np.uint8)
    n_model = int(model.sum())
    if n_model == 0:
        return {'verdict': 'moved', 'visible': 0.0, 'match': 0.0, 'behind': 0.0}
    px = max(3, int(round(W / 160)))                         # ~4 px at 640, 8 at 1280
    inner = cv2.erode(model, np.ones((2 * px + 1,) * 2, np.uint8)) > 0   # skip edges
    valid = np.isfinite(depth) & (depth > 0.05)
    m = inner & valid
    d = depth[m] - dr_[m]
    front = d < -gap
    vis = ~front                                   # pixels not hidden by an occluder
    nv = int(vis.sum())
    visible = nv / max(int(inner.sum()), 1)
    match = float((np.abs(d[vis]) < near).mean()) if nv else 0.0
    behind = float((d[vis] > gap).mean()) if nv else 0.0
    if visible < 0.25 or nv < 300:
        verdict = 'occluded'
    elif behind > 0.08 or match < 0.75:
        verdict = 'moved'
    else:
        verdict = 'ok'
    return {'verdict': verdict, 'visible': visible, 'match': match, 'behind': behind}


def save_lock(T_cam_obj, T_obj_ndi, K, size, note):
    os.makedirs(os.path.dirname(LOCK_FILE), exist_ok=True)
    with open(LOCK_FILE, 'w') as f:
        json.dump({'T_cam_obj': np.asarray(T_cam_obj).tolist(),
                   'T_obj_ndi': np.asarray(T_obj_ndi).tolist(),
                   'K': np.asarray(K).tolist(), 'image_size': list(size),
                   'note': note, 'saved': time.strftime('%Y-%m-%d %H:%M:%S')}, f, indent=1)


def load_lock(size):
    try:
        with open(LOCK_FILE) as f:
            d = json.load(f)
    except (OSError, ValueError):
        return None
    if d.get('image_size') != list(size):
        return None
    return d


def pose_spread(Ts):
    """(max rotation deviation deg, translation RMS mm) of poses around their mean."""
    Ts = np.asarray(Ts, float)
    Rm = Rotation.from_matrix(Ts[:, :3, :3]).mean()
    rot = max(np.degrees(np.linalg.norm((Rm.inv() * Rotation.from_matrix(T[:3, :3])).as_rotvec()))
              for T in Ts)
    tr = np.sqrt(((Ts[:, :3, 3] - Ts[:, :3, 3].mean(0)) ** 2).sum(1).mean()) * 1000
    return float(rot), float(tr)


def average_pose(Ts):
    Ts = np.asarray(Ts, float)
    T = np.eye(4)
    T[:3, :3] = Rotation.from_matrix(Ts[:, :3, :3]).mean().as_matrix()
    T[:3, 3] = Ts[:, :3, 3].mean(0)
    return T


def draw_axes(bgr, T_cam, K, length=0.08):
    """Draw X (red), Y (green), Z (blue) axes of pose T_cam on a BGR image."""
    pts = np.array([[0, 0, 0], [length, 0, 0], [0, length, 0], [0, 0, length]], float)
    P = pts @ T_cam[:3, :3].T + T_cam[:3, 3]
    if np.any(P[:, 2] <= 1e-3):
        return bgr
    uv = (P @ K.T)[:, :2] / P[:, 2:3]
    o = tuple(int(v) for v in np.round(uv[0]))
    for i, col in ((1, (0, 0, 255)), (2, (0, 255, 0)), (3, (255, 0, 0))):
        cv2.arrowedLine(bgr, o, tuple(int(v) for v in np.round(uv[i])), col, 3,
                        cv2.LINE_AA, tipLength=0.2)
    return bgr


# ----------------------------------------------------------------------
# CAD overlay + accuracy
# ----------------------------------------------------------------------

class ModelOverlay:
    """Render the FG CAD model at the tracked pose and draw it on the image.

    Shows a shaded semi-transparent model, its silhouette (yellow) and its
    visible sharp edges (white). Accuracy = how far the measured depth is
    from the rendered model depth, over pixels the model covers.
    """

    def __init__(self, mesh, glctx, edge_angle_deg=30.0):
        self.glctx = glctx
        self.tensors = make_mesh_tensors(mesh.copy())
        sharp = mesh.face_adjacency_angles > np.deg2rad(edge_angle_deg)
        self.edges = mesh.vertices[mesh.face_adjacency_edges[sharp]]  # (E,2,3)

    def render(self, K, T_cam_obj, H, W):
        pose = torch.as_tensor(T_cam_obj, device='cuda', dtype=torch.float)[None]
        color, depth, _ = nvdiffrast_render(
            K=K, H=H, W=W, ob_in_cams=pose, glctx=self.glctx,
            mesh_tensors=self.tensors, use_light=True)
        return color[0].cpu().numpy(), depth[0].cpu().numpy()

    def draw(self, bgr, K, T_cam_obj, depth_meas):
        H, W = depth_meas.shape
        color, depth_r = self.render(K, T_cam_obj, H, W)
        mask = depth_r > 0
        out = bgr.copy()
        if not mask.any():
            return out, None

        # shaded model, tinted cyan, blended over the camera image
        shade = (color.mean(axis=2, keepdims=True) * np.array([255, 220, 60])).astype(np.uint8)
        out[mask] = (0.5 * out[mask] + 0.5 * shade[mask]).astype(np.uint8)

        # silhouette
        cnts, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL,
                                   cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(out, cnts, -1, (0, 255, 255), 2)

        # visible sharp edges (endpoint depth must match the rendered surface)
        R, t = T_cam_obj[:3, :3], T_cam_obj[:3, 3]
        P = self.edges.reshape(-1, 3) @ R.T + t
        z = P[:, 2]
        uv = (P @ K.T)[:, :2] / np.maximum(z[:, None], 1e-6)
        ui = np.clip(np.round(uv).astype(int), [0, 0], [W - 1, H - 1])
        dr_at = depth_r[ui[:, 1], ui[:, 0]]
        vis = (z > 0) & (np.abs(dr_at - z) < 0.004)
        vis = vis.reshape(-1, 2).all(axis=1)
        for (a, b) in uv.reshape(-1, 2, 2)[vis]:
            cv2.line(out, tuple(np.round(a).astype(int)), tuple(np.round(b).astype(int)),
                     (255, 255, 255), 1, cv2.LINE_AA)

        # accuracy: measured vs rendered depth over the model's pixels
        valid = mask & (depth_meas > 0.01)
        stats = None
        if valid.sum() > 100:
            err = np.abs(depth_meas[valid] - depth_r[valid]) * 1000.0  # mm
            stats = {'median_mm': float(np.median(err)),
                     'within5mm': float((err < 5).mean() * 100.0),
                     'coverage': float(valid.sum() / mask.sum() * 100.0)}
        return out, stats


# ----------------------------------------------------------------------
# NDI frame from the CAD pose
# ----------------------------------------------------------------------

def large_faces(mesh):
    """Return the two large opposite faces as (centre, outward normal) in
    the CAD frame, using the thinnest bounding-box axis."""
    lo, hi = mesh.bounds
    ext = hi - lo
    thin = int(np.argmin(ext))
    centre = (lo + hi) / 2.0
    faces = []
    for sign, val in ((-1.0, lo[thin]), (1.0, hi[thin])):
        c = centre.copy()
        c[thin] = val
        n = np.zeros(3)
        n[thin] = sign
        faces.append((c, n))
    return faces, thin


def ndi_in_obj(face_centre, face_normal_out, thin_axis, yaw_deg):
    """T_obj_ndi: NDI frame expressed in the CAD frame."""
    z = -face_normal_out                      # +Z into the FG
    in_plane = [i for i in range(3) if i != thin_axis]
    x = np.zeros(3)
    x[in_plane[0]] = 1.0                      # base in-plane axis
    y = np.cross(z, x)
    # yaw about Z
    a = np.deg2rad(yaw_deg)
    xr = np.cos(a) * x + np.sin(a) * y
    yr = np.cross(z, xr)
    T = np.eye(4)
    T[:3, 0], T[:3, 1], T[:3, 2] = xr, yr, z
    T[:3, 3] = face_centre
    return T


def auto_yaw(T_cam_obj, face_centre, face_normal_out, thin_axis):
    """Pick the 90-degree yaw whose +X points most 'down' (+y in the image)."""
    best, best_score = 0, -np.inf
    for yaw in (0, 90, 180, 270):
        T = T_cam_obj @ ndi_in_obj(face_centre, face_normal_out, thin_axis, yaw)
        x_cam, y_cam = T[:3, 0], T[:3, 1]
        score = x_cam[1] - y_cam[0]           # X down (+y), Y left (-x)
        if score > best_score:
            best, best_score = yaw, score
    return best


# ----------------------------------------------------------------------
# ROS 2 TCP link (non-blocking reconnects)
# ----------------------------------------------------------------------

class RosLink:
    def __init__(self, host, port):
        self.addr = (host, port)
        self.sock = None
        self.next_try = 0.0

    def send(self, payload):
        now = time.time()
        if self.sock is None and now >= self.next_try:
            try:
                self.sock = socket.create_connection(self.addr, timeout=0.5)
                print(f'Connected to ROS 2 fg_pose_receiver on {self.addr[0]}:{self.addr[1]}')
            except OSError:
                self.sock = None
                self.next_try = now + 2.0
        if self.sock is None:
            return False
        try:
            self.sock.sendall((json.dumps(payload) + '\n').encode())
            return True
        except OSError:
            print('Lost connection to ROS 2 receiver; retrying...')
            self.sock.close()
            self.sock = None
            self.next_try = now + 2.0
            return False


class LatestSender:
    """Send binary payloads to a ROS 2 TCP receiver on a background thread.
    Only the newest payload is kept, so a slow consumer never slows tracking."""

    def __init__(self, host, port, name, rate_hz):
        import threading
        self.addr, self.name = (host, port), name
        self.period = 1.0 / rate_hz
        self.latest, self.t_sent = None, 0.0
        self.cv = threading.Condition()
        self.connected = False
        threading.Thread(target=self._run, daemon=True).start()

    def due(self):
        now = time.time()
        if now - self.t_sent < self.period:
            return False
        self.t_sent = now
        return True

    def put(self, payload):
        with self.cv:
            self.latest = payload
            self.cv.notify()

    def _run(self):
        sock = None
        while True:
            with self.cv:
                self.cv.wait_for(lambda: self.latest is not None)
                payload, self.latest = self.latest, None
            if sock is None:
                try:
                    sock = socket.create_connection(self.addr, timeout=1.0)
                    self.connected = True
                    print(f'{self.name} -> ROS 2 on {self.addr[0]}:{self.addr[1]}', flush=True)
                except OSError:
                    self.connected = False
                    time.sleep(2.0)
                    continue
            try:
                sock.sendall(payload)
            except OSError:
                sock.close()
                sock, self.connected = None, False


class ImageLink(LatestSender):
    """Colour image for `cam_image_annotator`.
    Wire format: b'IMGJ' + 9 float64 K (row-major) + uint32 len + JPEG bytes."""

    def __init__(self, host, port, rate_hz=15.0, quality=85):
        super().__init__(host, port, 'Camera image', rate_hz)
        self.quality = quality

    def offer(self, bgr, K):
        if not self.due():
            return
        ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if ok:
            self.put(b'IMGJ' + np.asarray(K, '<f8').tobytes()
                     + np.uint32(len(jpg)).tobytes() + jpg.tobytes())


class CloudLink(LatestSender):
    """Decimated, coloured point cloud for `cam_cloud_receiver`.
    Wire format: b'PCLD' + uint32 n + n*3 float32 xyz (camera optical frame,
    metres) + n*3 uint8 rgb."""

    def __init__(self, host, port, step=3, zmax=1.5, rate_hz=5.0):
        super().__init__(host, port, 'Point cloud', rate_hz)
        self.step, self.zmax = step, zmax

    def offer(self, rgb, depth, K):
        if not self.due():
            return
        s = self.step
        d = depth[::s, ::s]
        c = rgb[::s, ::s]
        v, u = np.mgrid[0:depth.shape[0]:s, 0:depth.shape[1]:s]
        ok = (d > 0.05) & (d < self.zmax)
        z = d[ok]
        x = (u[ok] - K[0, 2]) * z / K[0, 0]
        y = (v[ok] - K[1, 2]) * z / K[1, 1]
        xyz = np.stack([x, y, z], 1).astype(np.float32)
        self.put(b'PCLD' + np.uint32(len(z)).tobytes() + xyz.tobytes()
                 + c[ok].astype(np.uint8).tobytes())


def to_pose(T):
    """4x4 -> {'p': [x,y,z], 'q': [qx,qy,qz,qw]} (plain Python floats)"""
    T = np.asarray(T, dtype=np.float64)
    R = T[:3, :3]
    qw = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    qx = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    qy = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    qz = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    qx = np.copysign(qx, R[2, 1] - R[1, 2])
    qy = np.copysign(qy, R[0, 2] - R[2, 0])
    qz = np.copysign(qz, R[1, 0] - R[0, 1])
    return {'p': [float(v) for v in T[:3, 3]],
            'q': [float(qx), float(qy), float(qz), float(qw)]}


# ----------------------------------------------------------------------
# Main
# ----------------------------------------------------------------------

BOX_FILE = os.path.join(HERE, 'last_box.json')
K_BOX = None   # intrinsics of the current stream, stored with the box


def select_mask(color_bgr, depth_m, box=None):
    """Mask from a box: drawn by the user, or a saved one (camera is fixed)."""
    if box is None:
        box = cv2.selectROI(WIN, color_bgr, showCrosshair=True, fromCenter=False)
        x, y, w, h = [int(v) for v in box]
        if w and h:
            with open(BOX_FILE, 'w') as f:
                json.dump({'box': [x, y, w, h], 'image_size': list(depth_m.shape),
                           'K': K_BOX.tolist() if K_BOX is not None else None}, f)
    x, y, w, h = [int(v) for v in box]
    if w == 0 or h == 0:
        return None
    mask = np.zeros(depth_m.shape, bool)
    mask[y:y + h, x:x + w] = True
    d = depth_m[mask]
    d = d[d > 0.01]
    if d.size < 50:
        print('Not enough valid depth inside the box; try again.')
        return None
    med = np.median(d)
    # keep the FG body: depth near the box's median depth
    mask &= (depth_m > 0.01) & (np.abs(depth_m - med) < 0.10)
    return mask


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mesh', default=os.path.join(HERE, '..', 'planar fg.obj'))
    ap.add_argument('--host', default='localhost')
    ap.add_argument('--port', type=int, default=65433)
    ap.add_argument('--cloud-port', type=int, default=65434,
                    help='Point cloud to ROS 2 cam_cloud_receiver (0 = off)')
    ap.add_argument('--image-port', type=int, default=65435,
                    help='Colour image to ROS 2 cam_image_annotator (0 = off)')
    ap.add_argument('--cloud-step', type=int, default=0,
                    help='Point cloud decimation (every Nth pixel)')
    ap.add_argument('--width', type=int, default=1280,
                    help='Stream width (falls back to 640x480 if unsupported)')
    ap.add_argument('--height', type=int, default=720)
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--est-iter', type=int, default=5)
    ap.add_argument('--track-iter', type=int, default=2)
    ap.add_argument('--yaw-deg', type=float, default=None,
                    help='NDI in-plane rotation (deg). Default: auto at registration.')
    ap.add_argument('--no-depth-filter', action='store_true',
                    help='Disable RealSense spatial/temporal depth filtering')
    ap.add_argument('--no-smooth', action='store_true', help='Disable pose smoothing')
    ap.add_argument('--max-face-angle', type=float, default=60.0,
                    help='Orientation lock: max angle between the FG face normal '
                         'and the camera axis at registration (deg)')
    ap.add_argument('--fresh', action='store_true',
                    help='Ignore the saved FG pose and register again')
    ap.add_argument('--select', action='store_true',
                    help='Always ask for a new box at startup (ignore the saved one)')
    ap.add_argument('--smooth-min-cutoff', type=float, default=0.2,
                    help='Smoothing cutoff when still (Hz); lower = steadier, more lag')
    ap.add_argument('--no-lock', action='store_true',
                    help='Keep tracking every frame instead of locking the pose '
                         '(use if the FG or camera moves during a session)')
    ap.add_argument('--lock-frames', type=int, default=30,
                    help='Frames tracked/averaged after registration before refining+locking')
    ap.add_argument('--plane-refine', action='store_true',
                    help='Also correct the face tilt from a depth-plane fit. Off by default: '
                         'measured on this setup (D405 at ~0.6 m) it made the pose worse')
    ap.add_argument('--max-register-attempts', type=int, default=4,
                    help='Automatic re-registrations if a registration is rejected')
    ap.add_argument('--no-edge-refine', action='store_true',
                    help='Skip the front-face outline (image edge) correction')
    ap.add_argument('--max-refine-deg', type=float, default=10.0,
                    help='Reject a plane correction larger than this (deg)')
    ap.add_argument('--max-refine-mm', type=float, default=30.0,
                    help='Reject a plane correction moving the face more than this (mm)')
    ap.add_argument('--smooth-beta-t', type=float, default=4.0,
                    help='How fast smoothing relaxes with linear speed (Hz per m/s)')
    ap.add_argument('--smooth-beta-r', type=float, default=0.5,
                    help='How fast smoothing relaxes with angular speed (Hz per rad/s)')
    args = ap.parse_args()

    set_logging_format()
    set_seed(0)
    import logging
    logging.getLogger().setLevel(logging.WARNING)   # silence per-frame debug logs

    # ---------------- model ----------------
    mesh = trimesh.load(args.mesh, force='mesh')
    print(f'Mesh: {args.mesh}  extents (m): {np.round(mesh.extents, 4)}')
    faces, thin = large_faces(mesh)

    glctx = dr.RasterizeCudaContext()
    overlay = ModelOverlay(mesh, glctx)   # before FoundationPose re-centres the mesh
    est = FoundationPose(
        model_pts=mesh.vertices, model_normals=mesh.vertex_normals, mesh=mesh.copy(),
        scorer=ScorePredictor(), refiner=PoseRefinePredictor(),
        glctx=glctx, debug=0,
        debug_dir=os.path.join(HERE, 'debug'))

    # Orientation lock: the camera always sees one of the two large faces, so
    # only keep starting hypotheses whose large-face normal points within
    # `--max-face-angle` of the camera axis. Stops registration from fitting
    # the FG's top or side as its face.
    n_all = len(est.rot_grid)
    keep = est.rot_grid[:, 2, thin].abs() > np.cos(np.deg2rad(args.max_face_angle))
    est.rot_grid = est.rot_grid[keep]
    print(f'Orientation lock: {len(est.rot_grid)}/{n_all} hypotheses with a large face '
          f'within {args.max_face_angle:g} deg of the camera axis')

    # ---------------- camera ----------------
    pipe = rs.pipeline()
    profile = None
    for w, h in dict.fromkeys(((args.width, args.height), (848, 480), (640, 480))):
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, args.fps)
        cfg.enable_stream(rs.stream.color, w, h, rs.format.rgb8, args.fps)
        try:
            profile = pipe.start(cfg)
            print(f'Streaming {w}x{h} @ {args.fps} fps')
            break
        except RuntimeError as e:
            print(f'{w}x{h} not available ({e}); trying a lower resolution')
    if profile is None:
        sys.exit('Could not start the RealSense camera')

    # depth noise reduction (done in disparity space, as Intel recommends)
    depth_filters = [] if args.no_depth_filter else [
        rs.disparity_transform(True), rs.spatial_filter(), rs.temporal_filter(),
        rs.disparity_transform(False)]
    print('Depth filtering:', 'off' if args.no_depth_filter else 'spatial + temporal')

    pose_filter = None if args.no_smooth else PoseFilter(
        args.smooth_min_cutoff, args.smooth_beta_t, args.smooth_beta_r)
    print('Pose smoothing:', 'off' if args.no_smooth else
          f'One-Euro (min_cutoff={args.smooth_min_cutoff} Hz, '
          f'beta_t={args.smooth_beta_t}, beta_r={args.smooth_beta_r})')
    jit_raw, jit_out = Jitter(), Jitter()

    depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
    align = rs.align(rs.stream.color)
    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]])
    print(f'Camera K: fx={intr.fx:.1f} fy={intr.fy:.1f} cx={intr.ppx:.1f} cy={intr.ppy:.1f}')

    ros = RosLink(args.host, args.port)
    cloud_step = args.cloud_step or max(3, round(intr.width / 213))   # ~213 x 160 points
    cloud = CloudLink(args.host, args.cloud_port, step=cloud_step) \
        if args.cloud_port else None
    image_link = ImageLink(args.host, args.image_port) if args.image_port else None
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)

    global K_BOX
    K_BOX = K
    saved_box = None
    if not args.select and os.path.exists(BOX_FILE):
        with open(BOX_FILE) as f:
            saved = json.load(f)
        if saved.get('image_size') == [intr.height, intr.width]:
            saved_box = saved['box']
        elif saved.get('K'):
            # same camera, other resolution: map the box through the intrinsics
            K0 = np.array(saved['K'])
            x, y, w, h = saved['box']
            def m(px, py):
                return ((px - K0[0, 2]) * K[0, 0] / K0[0, 0] + K[0, 2],
                        (py - K0[1, 2]) * K[1, 1] / K0[1, 1] + K[1, 2])
            (ax, ay), (bx, by) = m(x, y), m(x + w, y + h)
            saved_box = [int(round(ax)), int(round(ay)), int(round(bx - ax)), int(round(by - ay))]
            print(f'Saved box converted to {intr.width}x{intr.height}: {saved_box}')

    T_obj_ndi = None
    tracking = False
    want_register = True
    show_model = True
    # after registration: 'settle' (track + collect) -> refine -> 'locked'
    phase, settle_T, settle_D, T_lock, lock_note = 'track', [], [], None, ''
    settle_G, settle_C = [], []
    last_box, reg_attempts = None, 0
    t_last = time.time()
    t_print = 0.0

    # restore the last locked FG pose (camera and FG haven't moved) so the
    # system works even if the FG is occluded at start-up; verified below
    moved_count, t_check, check_txt, restored = 0, 0.0, '', False
    if not args.select and not args.fresh:
        saved_lock = load_lock((intr.height, intr.width))
        if saved_lock:
            T_lock = np.array(saved_lock['T_cam_obj'])
            T_obj_ndi = np.array(saved_lock['T_obj_ndi'])
            T_cam_obj = T_lock
            phase, tracking, want_register, restored = 'locked', True, False, True
            lock_note = 'restored'
            print(f'Restored FG pose from {LOCK_FILE} (saved {saved_lock.get("saved", "?")}); '
                  f'verifying against the camera - occlusion is fine. '
                  f'(--fresh to ignore, r to re-register)', flush=True)

    try:
        while True:
            frames = align.process(pipe.wait_for_frames())
            cf, df = frames.get_color_frame(), frames.get_depth_frame()
            if not cf or not df:
                continue
            for flt in depth_filters:
                df = flt.process(df)
            df = df.as_depth_frame()
            rgb = np.asanyarray(cf.get_data()).copy()
            depth = np.asanyarray(df.get_data()).astype(np.float32) * depth_scale
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            if cloud:
                cloud.offer(rgb, depth, K)
            if image_link:
                image_link.offer(bgr, K)   # clean camera image (no overlay)

            if want_register:
                if saved_box is not None:
                    print(f'Using saved box {saved_box} (press r to draw a new one)')
                    mask = select_mask(bgr, depth, saved_box)
                    last_box, saved_box = saved_box, None   # 'r' later asks for a new box
                else:
                    print('Drag a box around the field generator, then ENTER/SPACE (c = cancel).')
                    mask = select_mask(bgr, depth)
                    try:
                        with open(BOX_FILE) as f:
                            last_box = json.load(f)['box']
                    except (OSError, ValueError, KeyError):
                        last_box = None
                want_register = False
                if mask is None:
                    continue
                T_cam_obj = est.register(K=K, rgb=rgb, depth=depth, ob_mask=mask,
                                         iteration=args.est_iter)
                # the face whose outward normal points at the camera is the origin face
                vis_face = min(faces, key=lambda f: (T_cam_obj[:3, :3] @ f[1])[2])
                yaw = args.yaw_deg if args.yaw_deg is not None else \
                    auto_yaw(T_cam_obj, vis_face[0], vis_face[1], thin)
                T_obj_ndi = ndi_in_obj(vis_face[0], vis_face[1], thin, yaw)
                print(f'Registered. Origin face centre (CAD) = {np.round(vis_face[0], 4)}, '
                      f'yaw = {yaw:g} deg  (pin with --yaw-deg {yaw:g})')
                tracking = True
                if pose_filter:
                    pose_filter.reset()
                phase = 'track' if args.no_lock else 'settle'
                settle_T, settle_D, T_lock, lock_note = [], [], None, ''
                settle_G, settle_C = [], []
                if phase == 'settle':
                    print(f'Settling: tracking {args.lock_frames} frames, then refining '
                          f'and locking the pose (r = re-register)', flush=True)
            elif tracking and phase != 'locked':
                T_cam_obj = est.track_one(rgb=rgb, depth=depth, K=K,
                                          iteration=args.track_iter)

            vis = bgr
            if tracking and phase == 'settle':
                settle_T.append(np.asarray(T_cam_obj, dtype=np.float64))
                settle_D.append(np.where(depth > 0, depth, np.nan))
                settle_G.append(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
                settle_C.append(bgr)
                if len(settle_T) >= args.lock_frames:
                    window = settle_T[len(settle_T) // 3:]               # skip first third
                    T_avg = average_pose(window)
                    T_lock, lock_note = T_avg, 'locked'
                    rot_sp, tr_sp = pose_spread(window)
                    bad = None
                    if rot_sp > 3.0 or tr_sp > 10.0:
                        bad = f'pose unstable while settling ({rot_sp:.1f} deg, {tr_sp:.1f} mm)'
                    if args.plane_refine and bad is None:
                        with np.errstate(all='ignore'):
                            D = np.nanmedian(np.stack(settle_D), axis=0)
                        T1, info = refine_front_face(
                            T_avg, D, K, vis_face[0], vis_face[1], thin, mesh.bounds)
                        if T1 is None:
                            print(f'Plane refine skipped: {info["reason"]}', flush=True)
                        elif (info['angle_deg'] > args.max_refine_deg
                              or abs(info['shift_mm']) > args.max_refine_mm
                              or info['inliers'] < 0.3 * info['points']):
                            bad = (f'front face disagrees with depth by {info["angle_deg"]:.1f} deg '
                                   f'/ {info["shift_mm"]:+.0f} mm '
                                   f'({info["inliers"]}/{info["points"]} plane inliers)')
                        else:
                            T_lock = T1
                            lock_note = (f'locked, plane {info["angle_deg"]:.1f} deg '
                                         f'{info["shift_mm"]:+.0f} mm')
                            print(f'Plane refine: tilt {info["angle_deg"]:.2f} deg, face moved '
                                  f'{info["shift_mm"]:+.1f} mm along its normal | '
                                  f'{info["inliers"]}/{info["points"]} plane inliers, '
                                  f'RMS {info["rms_mm"]:.2f} mm', flush=True)
                    if not args.no_edge_refine and bad is None:
                        G = np.median(np.stack(settle_G), axis=0).astype(np.uint8)
                        T2, e = refine_face_edges(T_lock, G, K, overlay, vis_face[0],
                                                  vis_face[1], thin, mesh.bounds)
                        if T2 is None:
                            print(f'Outline refine not applied ({e["reason"]}): '
                                  f'{e["rot_deg"]:+.2f} deg, shift '
                                  f'({e["shift_mm"][0]:+.1f}, {e["shift_mm"][1]:+.1f}) mm, '
                                  f'edge distance {e["cost_before_px"]:.2f} -> '
                                  f'{e["cost_after_px"]:.2f} px', flush=True)
                        else:
                            T_lock = T2
                            lock_note += (f', outline {e["rot_deg"]:+.1f} deg '
                                          f'{np.hypot(*e["shift_mm"]):.0f} mm')
                            print(f'Outline refine: in-plane rotation {e["rot_deg"]:+.2f} deg, '
                                  f'shift ({e["shift_mm"][0]:+.1f}, {e["shift_mm"][1]:+.1f}) mm | '
                                  f'edge distance {e["cost_before_px"]:.2f} -> '
                                  f'{e["cost_after_px"]:.2f} px', flush=True)
                    try:   # settle data for offline checks of the refinement steps
                        os.makedirs(os.path.join(HERE, 'debug'), exist_ok=True)
                        with np.errstate(all='ignore'):
                            np.savez_compressed(
                                os.path.join(HERE, 'debug', 'lock_dump.npz'),
                                T_avg=T_avg, T_lock=T_lock, K=K, T_obj_ndi=T_obj_ndi,
                                D=np.nanmedian(np.stack(settle_D), axis=0),
                                BGR=np.median(np.stack(settle_C), axis=0).astype(np.uint8),
                                face_centre=vis_face[0], face_normal=vis_face[1], thin=thin)
                    except Exception as ex:
                        print(f'(could not save lock_dump: {ex})', flush=True)
                    settle_D, settle_G, settle_C = [], [], []
                    if bad and reg_attempts < args.max_register_attempts and last_box is not None:
                        reg_attempts += 1
                        print(f'Registration rejected: {bad}. Re-registering automatically '
                              f'(attempt {reg_attempts + 1}/{args.max_register_attempts + 1})',
                              flush=True)
                        saved_box, want_register, tracking = last_box, True, False
                        continue
                    if bad:
                        print(f'WARNING: {bad}; giving up after {reg_attempts + 1} attempts. '
                              f'Tracking live instead of locking - press r to try again '
                              f'(or draw a tighter box).', flush=True)
                        phase, lock_note = 'track', ''
                    else:
                        phase = 'locked'
                        reg_attempts = 0
                        print(f'Pose LOCKED ({lock_note}; settle spread {rot_sp:.2f} deg, '
                              f'{tr_sp:.1f} mm). Press r to re-register.', flush=True)
                        save_lock(T_lock, T_obj_ndi, K, (intr.height, intr.width), lock_note)
                        moved_count, t_check = 0, time.time()
            if tracking and phase == 'locked':
                T_raw = T_lock
                T_cam_obj = T_lock
                # every 2 s: is the FG still there? (occlusion doesn't count)
                if time.time() - t_check > (0.3 if restored else 2.0):
                    t_check = time.time()
                    chk = check_pose(T_lock, depth, K, overlay)
                    check_txt = (f'check {chk["verdict"]}: {chk["visible"] * 100:.0f}% visible, '
                                 f'{chk["match"] * 100:.0f}% match')
                    if chk['verdict'] == 'moved':
                        moved_count += 1
                    elif chk['verdict'] == 'ok':
                        moved_count = 0
                    if restored and chk['verdict'] != 'moved':
                        print(f'Restored pose {"verified" if chk["verdict"] == "ok" else "kept (FG occluded, cannot verify yet)"}: '
                              f'{check_txt}', flush=True)
                        restored = False
                    if moved_count >= 3:
                        print(f'FG or camera has MOVED ({check_txt}) - re-registering.',
                              flush=True)
                        saved_box = saved_box or last_box
                        want_register, tracking, moved_count, restored = True, False, 0, False
                        continue
            elif tracking:
                # FoundationPose keeps tracking from its own raw pose; only the
                # output (overlay + ROS) uses the smoothed pose
                T_raw = np.asarray(T_cam_obj, dtype=np.float64)
                T_cam_obj = pose_filter(T_raw, time.time()) if pose_filter else T_raw
            if tracking:
                T_cam_ndi = T_cam_obj @ T_obj_ndi
                jit_raw.add(T_raw @ T_obj_ndi)
                jit_out.add(T_cam_ndi)
                ros.send({'type': 'fg_pose', 'stamp': time.time(),
                          'cam_to_fg': to_pose(T_cam_obj),
                          'cam_to_ndi': to_pose(T_cam_ndi)})
                stats = None
                if show_model:
                    vis, stats = overlay.draw(bgr, K, T_cam_obj, depth)
                vis = draw_axes(vis, T_cam_ndi, K, length=0.08)
                p = T_cam_ndi[:3, 3]
                cv2.putText(vis, f'NDI origin (cam): {p[0]:+.3f} {p[1]:+.3f} {p[2]:+.3f} m',
                            (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
                state = (f'{lock_note.upper()} | {check_txt}' if phase == 'locked' else
                         f'SETTLING {len(settle_T)}/{args.lock_frames}' if phase == 'settle'
                         else 'TRACKING')
                cv2.putText(vis, state, (10, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                            (255, 255, 255), 2)
                if time.time() - t_print > 1.0:
                    t_print = time.time()
                    acc = (f"median {stats['median_mm']:.1f} mm, {stats['within5mm']:.0f}% < 5 mm"
                           if stats else 'n/a')
                    jr, jo = jit_raw.stats(), jit_out.stats()
                    jit = (f'jitter raw {jr[0]:.1f} mm/{jr[1]:.2f} deg -> '
                           f'out {jo[0]:.1f} mm/{jo[1]:.2f} deg' if jr and jo else 'jitter n/a')
                    if phase == 'locked':
                        jit = 'pose locked'
                    print(f'NDI origin (cam) [{p[0]:+.3f} {p[1]:+.3f} {p[2]:+.3f}] m | '
                          f'{jit} | CAD vs depth: {acc} | ROS {"ok" if ros.sock else "waiting"}',
                          flush=True)
                if stats:
                    good =stats['median_mm'] < 3 and stats['within5mm'] > 80
                    cv2.putText(vis, f"CAD vs depth: median {stats['median_mm']:.1f} mm | "
                                     f"{stats['within5mm']:.0f}% within 5 mm | "
                                     f"depth coverage {stats['coverage']:.0f}%",
                                (10, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                (0, 255, 0) if good else (0, 165, 255), 2)

            now = time.time()
            fps = 1.0 / max(now - t_last, 1e-6)
            t_last = now
            status = 'ROS: connected' if ros.sock else 'ROS: waiting for receiver'
            cv2.putText(vis, f'{fps:4.1f} FPS | {status} | r: re-register  m: model  q: quit',
                        (10, vis.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (255, 255, 0), 1)
            cv2.imshow(WIN, vis)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('r'):
                want_register, reg_attempts = True, 0
            if key == ord('m'):
                show_model = not show_model
    finally:
        pipe.stop()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()

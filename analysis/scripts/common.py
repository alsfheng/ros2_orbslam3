"""Shared loaders and geometry helpers for the real-environment consistency analysis.

All units are metres unless a name says otherwise.
"""

from __future__ import annotations

import json
import os
from dataclasses import dataclass, asdict

# Open3D's RANSAC consumes its RNG from OpenMP worker threads, so the result
# depends on the thread count even with a fixed seed. Pin it to one thread
# before Open3D is imported anywhere, so every rerun reproduces exactly.
os.environ.setdefault("OMP_NUM_THREADS", "1")

import numpy as np

# ---------------------------------------------------------------- paths

HOME = os.path.expanduser("~")
KFT_PATH = os.path.join(
    HOME, "ros2_ws/KFT/KeyFrameTrajectory_2026.08.28_13.29_my_office_v2.txt"
)
PCD_PATH = os.path.join(
    HOME, "ros2_ws/MPC/MapPointCloud_2026.08.28_13.29_my_office_v2.pcd"
)
PLY_PATH = os.path.join(
    HOME, "ros2_ws/MPC/MapPointCloud_2026.08.28_13.29_my_office_v2.ply"
)

ANALYSIS_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
FIG_DIR = os.path.join(ANALYSIS_DIR, "figures")
DATA_DIR = os.path.join(ANALYSIS_DIR, "data")
MEASUREMENTS_CSV = os.path.join(ANALYSIS_DIR, "room_measurements.csv")

os.makedirs(FIG_DIR, exist_ok=True)
os.makedirs(DATA_DIR, exist_ok=True)

# RANSAC parameters, fixed by the task brief.
RANSAC_DIST = 0.02          # m
RANSAC_N = 3
RANSAC_ITERS = 1000
RANSAC_SEED = 0             # deterministic reruns
MIN_PLANE_INLIERS = 150     # a plane below this is reported but not used as a surface


# ---------------------------------------------------------------- I/O

def load_trajectory(path: str = KFT_PATH) -> np.ndarray:
    """TUM format: timestamp tx ty tz qx qy qz qw. Returns (N, 8)."""
    rows = []
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            rows.append([float(v) for v in line.split()])
    traj = np.asarray(rows, dtype=float)
    if traj.ndim != 2 or traj.shape[1] != 8:
        raise ValueError(f"{path}: expected 8 columns, got {traj.shape}")
    return traj


def quat_to_R(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Hamilton quaternion (x, y, z, w) -> rotation matrix."""
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return np.array([
        [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
        [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
        [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
    ])


def estimate_up(traj: np.ndarray) -> np.ndarray:
    """World-frame 'up' from the keyframe orientations.

    ORB-SLAM3 reports poses in the camera optical convention of the first
    keyframe: +x right, +y down, +z forward. The per-keyframe world-frame y
    axis is therefore gravity-down whenever the operator holds the camera
    roughly upright, which is the case for a handheld office scan.

    The estimate is the dominant eigenvector of sum(d d^T) rather than the
    arithmetic mean, so a few strongly tilted keyframes cannot drag it.
    """
    downs = np.array([quat_to_R(qx, qy, qz, qw)[:, 1]
                      for _, _, _, _, qx, qy, qz, qw in traj])
    _, vecs = np.linalg.eigh(downs.T @ downs)
    down = vecs[:, -1]
    if float(down @ downs.mean(axis=0)) < 0:
        down = -down
    return -down / np.linalg.norm(down)


# ---------------------------------------------------------------- planes

@dataclass
class PlaneFit:
    """A total-least-squares plane, refit from RANSAC inliers."""
    name: str
    normal: list       # unit normal (a, b, c)
    d: float           # plane is n . x + d = 0
    n_inliers: int
    rms_mm: float
    mad_mm: float      # mean |residual|
    std_mm: float
    p95_mm: float
    max_mm: float
    centroid: list
    extent_m: list     # in-plane extent along the two principal in-plane axes
    ransac_normal: list
    ransac_d: float
    orientation: str   # 'horizontal' | 'vertical' | 'oblique'
    height_along_up: float

    def to_dict(self):
        return asdict(self)

    def signed_distance(self, pts: np.ndarray) -> np.ndarray:
        return pts @ np.asarray(self.normal) + self.d

    def equation(self) -> str:
        a, b, c = self.normal
        return f"{a:+.6f}x {b:+.6f}y {c:+.6f}z {self.d:+.6f} = 0"


def tls_plane(points: np.ndarray):
    """Total-least-squares plane through `points`.

    Returns (unit normal, d) with the plane as n . x + d = 0. The normal is the
    smallest-singular-value right singular vector of the mean-centred points,
    which is the least-squares minimiser of summed squared orthogonal distance.
    """
    c = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - c, full_matrices=False)
    n = vt[-1]
    n = n / np.linalg.norm(n)
    return n, float(-n @ c)


def inplane_extent(points: np.ndarray, normal: np.ndarray) -> list:
    """Extent of `points` along the two in-plane principal axes."""
    c = points.mean(axis=0)
    p = points - c
    p = p - np.outer(p @ normal, normal)
    _, _, vt = np.linalg.svd(p, full_matrices=False)
    return [float(np.ptp(p @ vt[0])), float(np.ptp(p @ vt[1]))]


# A surface counts as horizontal or vertical only if its normal is within this
# many degrees of the gravity axis or of the horizontal plane. Anything between
# is called oblique rather than being forced into a room-surface label.
ORIENTATION_TOL_DEG = 15.0


def classify(normal: np.ndarray, up: np.ndarray) -> str:
    tilt = np.degrees(np.arccos(np.clip(abs(float(normal @ up)), 0.0, 1.0)))
    if tilt <= ORIENTATION_TOL_DEG:
        return "horizontal"
    if tilt >= 90.0 - ORIENTATION_TOL_DEG:
        return "vertical"
    return "oblique"


def orient_normal(normal: np.ndarray, d: float, ref: np.ndarray):
    """Flip (n, d) so the normal points along `ref`. Keeps signs comparable."""
    if float(normal @ ref) < 0:
        return -normal, -d
    return normal, d


def angle_between(n1, n2) -> float:
    """Unsigned angle in degrees between two directions, folded into [0, 90]."""
    c = abs(float(np.dot(n1, n2)) / (np.linalg.norm(n1) * np.linalg.norm(n2)))
    return float(np.degrees(np.arccos(np.clip(c, -1.0, 1.0))))


# ---------------------------------------------------------------- misc

def dump_json(name: str, obj) -> str:
    path = os.path.join(DATA_DIR, name)
    with open(path, "w") as fh:
        json.dump(obj, fh, indent=2, default=float)
    return path


def load_json(name: str):
    with open(os.path.join(DATA_DIR, name)) as fh:
        return json.load(fh)

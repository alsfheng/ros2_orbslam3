"""Plane extraction for a sparse ORB-SLAM3 map point cloud.

Why this is not a bare loop over `segment_plane`
------------------------------------------------
The brief specifies RANSAC with a 0.02 m distance threshold followed by a
total-least-squares refit of the inliers. That recipe assumes a dense scan
where a real surface dominates its neighbourhood. This cloud is a *sparse*
ORB-SLAM3 map: 13 643 triangulated feature points spread over a room. Run
bare, `segment_plane` happily returns "planes" that slice diagonally across
several metres of unrelated structure, because at 2 cm tolerance a diffuse
point set always admits some slab containing a large fraction of it.

Such a degenerate fit is easy to recognise: its inliers fill the tolerance
band uniformly, so its RMS residual approaches that of a uniform distribution
on [-t, +t], namely t / sqrt(3) = 11.55 mm for t = 0.02 m. A genuine surface
sits well below that.

Two guards are therefore applied *before* the TLS refit, and both are reported:

1. RANSAC is run inside spatially connected components (DBSCAN, eps 0.15 m),
   so a hypothesis cannot span disconnected parts of the room.
2. Inliers whose local surface normal (PCA over the 30 nearest neighbours
   within 0.15 m) disagrees with the hypothesis normal by more than 40 deg are
   dropped, and only the largest connected component of what remains (DBSCAN,
   eps 0.25 m) is kept.

The RANSAC parameters themselves are exactly as the brief specifies. The
reported plane is always the total-least-squares refit of the retained
inliers, never the RANSAC hypothesis.
"""

from __future__ import annotations

# `common` pins OMP_NUM_THREADS; it must be imported before Open3D so the
# OpenMP runtime starts single-threaded and RANSAC becomes reproducible.
from common import (
    RANSAC_DIST, RANSAC_N, RANSAC_ITERS, MIN_PLANE_INLIERS,
    PlaneFit, tls_plane, inplane_extent, classify,
)

import numpy as np
import open3d as o3d

# RMS a fit would reach if its inliers merely filled the +/- t tolerance band.
DEGENERATE_RMS_MM = RANSAC_DIST / np.sqrt(3.0) * 1000.0     # 11.55 mm

NORMAL_AGREE_DEG = 40.0
COMPONENT_EPS = 0.15        # m, DBSCAN radius for spatial components
INLIER_EPS = 0.25           # m, DBSCAN radius for the inlier-connectivity check
COMPONENT_MIN_PTS = 15
MIN_CLUSTER_PTS = 200       # components smaller than this are not searched
MIN_EXTENT_M = 0.30         # a surface must be at least this wide in plane
MAX_PLANES_PER_CLUSTER = 6

# Acceptance: RMS must be clearly below the degenerate level.
ACCEPT_RMS_FRACTION = 0.80  # accept if rms < 0.80 * 11.55 mm = 9.24 mm


def local_normals(pts: np.ndarray) -> np.ndarray:
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    pcd.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.15, max_nn=30))
    return np.asarray(pcd.normals)


def _largest_component(pts: np.ndarray, idx: np.ndarray) -> np.ndarray:
    if len(idx) < COMPONENT_MIN_PTS:
        return idx
    sub = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts[idx]))
    lab = np.asarray(sub.cluster_dbscan(INLIER_EPS, 10, print_progress=False))
    if lab.size == 0 or lab.max() < 0:
        return idx
    keep = np.bincount(lab[lab >= 0]).argmax()
    return idx[lab == keep]


def spatial_components(pts: np.ndarray):
    pcd = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
    lab = np.asarray(pcd.cluster_dbscan(COMPONENT_EPS, COMPONENT_MIN_PTS,
                                        print_progress=False))
    comps = []
    for c in range(lab.max() + 1):
        idx = np.where(lab == c)[0]
        if len(idx) >= MIN_CLUSTER_PTS:
            comps.append(idx)
    comps.sort(key=len, reverse=True)
    return comps, lab


def extract_planes(pts: np.ndarray, up: np.ndarray, seed: int = 0):
    """Return (candidates, labels) where each candidate is a dict.

    `candidates` holds every hypothesis that survived the two guards and had at
    least MIN_PLANE_INLIERS retained inliers, accepted or not. `labels` maps
    every point index to its plane index, or -1.
    """
    o3d.utility.random.seed(seed)
    normals = local_normals(pts)
    cos_tol = np.cos(np.radians(NORMAL_AGREE_DEG))

    comps, _ = spatial_components(pts)
    candidates = []
    labels = np.full(len(pts), -1, dtype=int)

    for ci, comp in enumerate(comps):
        remaining = comp.copy()
        for _ in range(MAX_PLANES_PER_CLUSTER):
            if len(remaining) < MIN_PLANE_INLIERS:
                break
            sub = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts[remaining]))
            model, inl = sub.segment_plane(RANSAC_DIST, RANSAC_N, RANSAC_ITERS)
            inl = np.asarray(inl)
            if len(inl) < MIN_PLANE_INLIERS:
                break
            raw = remaining[inl]

            rn = np.asarray(model[:3], dtype=float)
            rd = float(model[3]) / np.linalg.norm(rn)
            rn = rn / np.linalg.norm(rn)

            kept = raw[np.abs(normals[raw] @ rn) > cos_tol]
            kept = _largest_component(pts, kept)

            # Always consume something, so the loop terminates.
            remaining = np.setdiff1d(remaining,
                                     kept if len(kept) >= MIN_PLANE_INLIERS else raw)

            if len(kept) < MIN_PLANE_INLIERS:
                continue

            n, d = tls_plane(pts[kept])
            if float(n @ rn) < 0:
                n, d = -n, -d
            res_mm = (pts[kept] @ n + d) * 1000.0
            ext = inplane_extent(pts[kept], n)
            rms = float(np.sqrt((res_mm ** 2).mean()))
            accepted = (rms < ACCEPT_RMS_FRACTION * DEGENERATE_RMS_MM
                        and min(ext) >= 0.10 and max(ext) >= MIN_EXTENT_M)

            candidates.append({
                "component": ci,
                "indices": kept,
                "normal": n,
                "d": d,
                "ransac_normal": rn,
                "ransac_d": rd,
                "n_raw_inliers": int(len(raw)),
                "n_inliers": int(len(kept)),
                "residuals_mm": res_mm,
                "rms_mm": rms,
                "mad_mm": float(np.abs(res_mm).mean()),
                "std_mm": float(res_mm.std(ddof=1)),
                "p95_mm": float(np.percentile(np.abs(res_mm), 95)),
                "max_mm": float(np.abs(res_mm).max()),
                "extent_m": ext,
                "orientation": classify(n, up),
                "height_along_up": float(pts[kept].mean(axis=0) @ up),
                "centroid": pts[kept].mean(axis=0),
                "accepted": bool(accepted),
                "degeneracy_ratio": rms / DEGENERATE_RMS_MM,
            })

    candidates.sort(key=lambda c: (-c["accepted"], c["rms_mm"]))
    for k, c in enumerate(candidates):
        c["index"] = k
        if c["accepted"]:
            labels[c["indices"]] = k
    return candidates, labels


def to_planefit(c: dict, name: str) -> PlaneFit:
    return PlaneFit(
        name=name,
        normal=list(map(float, c["normal"])),
        d=float(c["d"]),
        n_inliers=c["n_inliers"],
        rms_mm=c["rms_mm"],
        mad_mm=c["mad_mm"],
        std_mm=c["std_mm"],
        p95_mm=c["p95_mm"],
        max_mm=c["max_mm"],
        centroid=list(map(float, c["centroid"])),
        extent_m=list(map(float, c["extent_m"])),
        ransac_normal=list(map(float, c["ransac_normal"])),
        ransac_d=float(c["ransac_d"]),
        orientation=c["orientation"],
        height_along_up=c["height_along_up"],
    )

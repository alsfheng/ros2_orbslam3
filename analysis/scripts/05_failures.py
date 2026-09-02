#!/usr/bin/env python3
"""Section 5: failure and limitation reporting.

Checks, in order:
  * whether a floor or a ceiling was captured at all;
  * angular and vertical coverage of the map around the camera;
  * whether any pair of surfaces looks like a duplicated (doubled) structure;
  * how thick each connected structure is when a single plane is forced
    through it, which is the quantitative form of "these bands are not walls";
  * keyframe timing gaps, which mark stretches with no new keyframe.
"""

from __future__ import annotations

import itertools

from common import (
    PCD_PATH, FIG_DIR, load_trajectory, estimate_up, quat_to_R,
    tls_plane, angle_between, dump_json, load_json,
)
import planes as P  # noqa: E402

import numpy as np  # noqa: E402
import open3d as o3d  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

DUP_MAX_ANGLE_DEG = 8.0       # near-parallel
DUP_MIN_SEP_M = 0.03          # closer than this is one surface, not two
DUP_MAX_SEP_M = 0.40          # further than this is ordinary room structure
DUP_MIN_OVERLAP = 0.30        # in-plane footprint overlap fraction
KEYFRAME_GAP_S = 3.0


def footprint_overlap(pa, pb, normal):
    """Fraction of the smaller in-plane bounding box shared by both patches."""
    ref = np.array([0.0, 0.0, 1.0])
    if abs(float(ref @ normal)) > 0.9:
        ref = np.array([1.0, 0.0, 0.0])
    u = ref - (ref @ normal) * normal
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)
    box = lambda q: (q @ u, q @ v)                     # noqa: E731
    au, av = box(pa)
    bu, bv = box(pb)
    iu = max(0.0, min(au.max(), bu.max()) - max(au.min(), bu.min()))
    iv = max(0.0, min(av.max(), bv.max()) - max(av.min(), bv.min()))
    aa = np.ptp(au) * np.ptp(av)
    ab = np.ptp(bu) * np.ptp(bv)
    denom = min(aa, ab)
    return float(iu * iv / denom) if denom > 1e-9 else 0.0


def main():
    pts = np.asarray(o3d.io.read_point_cloud(PCD_PATH).points)
    traj = load_trajectory()
    poses = traj[:, 1:4]
    up = estimate_up(traj)
    planes_json = load_json("02_planes.json")
    surfaces = [s for s in planes_json["surfaces"] if s["accepted"]]

    e1 = np.array([1.0, 0.0, 0.0])
    e1 -= (e1 @ up) * up
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(up, e1)

    h_pts = pts @ up
    h_cam = poses @ up
    cam_h = float(h_cam.mean())

    # ---------------- floor / ceiling
    horiz = [s for s in surfaces if s["orientation"] == "horizontal"]
    below = [s for s in horiz if s["height_along_up_m"] < cam_h - 0.8]
    above = [s for s in horiz if s["height_along_up_m"] > cam_h + 0.8]
    floor_ceiling = {
        "mean_camera_height_along_up_m": cam_h,
        "lowest_map_point_below_camera_m": float(cam_h - h_pts.min()),
        "highest_map_point_above_camera_m": float(h_pts.max() - cam_h),
        "n_points_more_than_1m_below_camera": int((h_pts < cam_h - 1.0).sum()),
        "n_points_more_than_1m_above_camera": int((h_pts > cam_h + 1.0).sum()),
        "floor_segmented": bool(below),
        "ceiling_segmented": bool(above),
        "horizontal_surface_heights_rel_camera_m": [
            float(s["height_along_up_m"] - cam_h) for s in horiz],
    }

    # ---------------- coverage around the camera
    centre = poses.mean(axis=0)
    rel = pts - centre
    az = np.degrees(np.arctan2(rel @ e2, rel @ e1)) % 360.0
    el = np.degrees(np.arcsin(np.clip((rel @ up) / np.linalg.norm(rel, axis=1), -1, 1)))
    az_hist, az_edges = np.histogram(az, bins=36, range=(0, 360))
    el_hist, el_edges = np.histogram(el, bins=36, range=(-90, 90))
    empty_az = [[float(az_edges[i]), float(az_edges[i + 1])]
                for i in np.where(az_hist < 0.2 * az_hist.mean())[0]]
    coverage = {
        "azimuth_bin_deg": 10.0,
        "azimuth_counts": az_hist.tolist(),
        "sparse_azimuth_sectors_deg": empty_az,
        "elevation_bin_deg": 5.0,
        "elevation_counts": el_hist.tolist(),
        "elevation_p01_deg": float(np.percentile(el, 1)),
        "elevation_p99_deg": float(np.percentile(el, 99)),
        "frac_points_below_minus30_deg": float((el < -30).mean()),
        "frac_points_above_plus30_deg": float((el > 30).mean()),
    }

    # ---------------- duplicated surfaces
    dup = []
    idx = np.load(f"{FIG_DIR}/../data/02_plane_inliers.npz")
    for a, b in itertools.combinations(surfaces, 2):
        na, nb = np.asarray(a["normal"]), np.asarray(b["normal"])
        ang = angle_between(na, nb)
        if ang > DUP_MAX_ANGLE_DEG:
            continue
        sep = float(abs((np.asarray(b["centroid"]) - np.asarray(a["centroid"])) @ na))
        if not (DUP_MIN_SEP_M <= sep <= DUP_MAX_SEP_M):
            continue
        ov = footprint_overlap(pts[idx[a["name"]]], pts[idx[b["name"]]], na)
        if ov >= DUP_MIN_OVERLAP:
            dup.append({"pair": f"{a['name']}-{b['name']}", "angle_deg": ang,
                        "separation_m": sep, "footprint_overlap": ov})

    # ---------------- structure thickness: are the big bands actually walls?
    comps, _ = P.spatial_components(pts)
    thickness = []
    for i, comp in enumerate(comps[:6]):
        q = pts[comp]
        n, d = tls_plane(q)
        r = (q @ n + d) * 1000.0
        hz = np.column_stack([q @ e1, q @ e2])
        hzc = hz - hz.mean(axis=0)
        _, _, vt = np.linalg.svd(hzc, full_matrices=False)
        rv = (hzc @ vt[1]) * 1000.0
        thickness.append({
            "component": i,
            "n_points": int(len(comp)),
            "horizontal_length_m": float(np.ptp(hzc @ vt[0])),
            "best_plane_rms_mm": float(np.sqrt((r ** 2).mean())),
            "best_vertical_plane_rms_mm": float(np.sqrt((rv ** 2).mean())),
            "best_vertical_plane_p95_mm": float(np.percentile(np.abs(rv), 95)),
            "extent_m": (q.max(axis=0) - q.min(axis=0)).tolist(),
        })

    # ---------------- keyframe timing gaps
    dt = np.diff(traj[:, 0])
    step = np.linalg.norm(np.diff(poses, axis=0), axis=1)
    gaps = [{"after_keyframe": int(i), "dt_s": float(dt[i]),
             "step_m": float(step[i]),
             "t_since_start_s": float(traj[i, 0] - traj[0, 0])}
            for i in np.where(dt > KEYFRAME_GAP_S)[0]]
    rots = [quat_to_R(*r[4:8]) for r in traj]
    per_kf_rot = np.array([
        np.degrees(np.arccos(np.clip((np.trace(rots[i].T @ rots[i + 1]) - 1) / 2, -1, 1)))
        for i in range(len(rots) - 1)])
    timing = {
        "gap_threshold_s": KEYFRAME_GAP_S,
        "n_gaps": len(gaps),
        "gaps": gaps,
        "max_step_m": float(step.max()),
        "max_speed_m_per_s": float((step / dt).max()),
        "total_rotation_deg": float(per_kf_rot.sum()),
        "max_rotation_between_keyframes_deg": float(per_kf_rot.max()),
    }

    # ---------------- figure: coverage and the missing floor / ceiling
    fig, axes = plt.subplots(1, 3, figsize=(17, 5), dpi=140)

    ax = axes[0]
    ax.bar((az_edges[:-1] + 5), az_hist, width=9, color="#3b6ea5")
    ax.set_xlabel("azimuth around the camera [deg]")
    ax.set_ylabel("map points")
    ax.set_title("Angular coverage: full 360 deg sweep")
    ax.grid(alpha=0.25, axis="y")

    ax = axes[1]
    ax.barh((el_edges[:-1] + 2.5), el_hist, height=4.5, color="#a5623b")
    ax.axhline(0, color="k", lw=0.8)
    ax.set_ylim(-90, 90)
    ax.set_ylabel("elevation from the camera [deg]")
    ax.set_xlabel("map points")
    ax.set_title("Vertical coverage: nothing near the floor or the ceiling")
    ax.grid(alpha=0.25, axis="x")

    ax = axes[2]
    ax.hist(h_pts - cam_h, bins=60, color="#4a7a4a", orientation="horizontal")
    ax.axhline(0, color="crimson", lw=1.2, label="mean camera height")
    ax.set_ylabel("height relative to the camera [m]")
    ax.set_xlabel("map points")
    ax.set_title("Height distribution of map points")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.25, axis="x")

    fig.tight_layout()
    fig.savefig(f"{FIG_DIR}/11_coverage.png", bbox_inches="tight")
    plt.close(fig)

    # ---------------- figure: the three large bands are not planar walls
    fig, axes = plt.subplots(1, 2, figsize=(15, 6.5), dpi=140)
    g = pts @ np.column_stack([e1, e2, up])
    tg = poses @ np.column_stack([e1, e2, up])
    ax = axes[0]
    ax.scatter(g[:, 0], g[:, 1], s=1.0, c="0.85", linewidths=0)
    for i, comp in enumerate(comps[:4]):
        ax.scatter(g[comp, 0], g[comp, 1], s=2.5, linewidths=0,
                   label=f"structure {i}: n={len(comp)}, "
                         f"{thickness[i]['best_vertical_plane_rms_mm']:.0f} mm thick")
    ax.plot(tg[:, 0], tg[:, 1], color="crimson", lw=1.3)
    glo = np.percentile(g, 0.5, axis=0) - 0.2
    ghi = np.percentile(g, 99.5, axis=0) + 0.2
    ax.set_xlim(glo[0], ghi[0])
    ax.set_ylim(glo[1], ghi[1])
    ax.set_aspect("equal")
    ax.set_xlabel("horizontal 1 [m]")
    ax.set_ylabel("horizontal 2 [m]")
    ax.set_title("Large connected structures, seen from above")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.25)

    ax = axes[1]
    for i, comp in enumerate(comps[:4]):
        q = pts[comp]
        hz = np.column_stack([q @ e1, q @ e2])
        hzc = hz - hz.mean(axis=0)
        _, _, vt = np.linalg.svd(hzc, full_matrices=False)
        ax.hist((hzc @ vt[1]) * 1000.0, bins=60, range=(-500, 500),
                histtype="step", lw=1.6, label=f"structure {i}")
    ax.axvline(-20, color="k", ls=":", lw=1.0)
    ax.axvline(20, color="k", ls=":", lw=1.0,
               label="RANSAC tolerance, +/- 20 mm")
    ax.set_xlabel("distance to the best-fit vertical plane [mm]")
    ax.set_ylabel("map points")
    ax.set_title("Depth spread of each structure: hundreds of mm, not a flat wall")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.25)
    fig.tight_layout()
    fig.savefig(f"{FIG_DIR}/12_structures_not_walls.png", bbox_inches="tight")
    plt.close(fig)

    out = {
        "floor_ceiling": floor_ceiling,
        "coverage": coverage,
        "duplicate_surface_candidates": dup,
        "duplicate_test": {
            "max_angle_deg": DUP_MAX_ANGLE_DEG,
            "separation_window_m": [DUP_MIN_SEP_M, DUP_MAX_SEP_M],
            "min_footprint_overlap": DUP_MIN_OVERLAP,
            "n_found": len(dup),
        },
        "structure_thickness": thickness,
        "keyframe_timing": timing,
    }
    dump_json("05_failures.json", out)

    print("floor segmented:", floor_ceiling["floor_segmented"],
          " ceiling segmented:", floor_ceiling["ceiling_segmented"])
    print(f"lowest map point is {floor_ceiling['lowest_map_point_below_camera_m']:.2f} m "
          f"below the camera; highest is "
          f"{floor_ceiling['highest_map_point_above_camera_m']:.2f} m above")
    print("duplicate-surface candidates:", len(dup), dup)
    print("structure thickness (best-fit vertical plane RMS):")
    for t in thickness:
        print(f"  structure {t['component']}: n={t['n_points']:<5} "
              f"length={t['horizontal_length_m']:.2f} m  "
              f"rms={t['best_vertical_plane_rms_mm']:6.1f} mm  "
              f"p95={t['best_vertical_plane_p95_mm']:6.1f} mm")
    print(f"keyframe gaps over {KEYFRAME_GAP_S} s: {len(gaps)}")


if __name__ == "__main__":
    main()

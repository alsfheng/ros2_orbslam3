#!/usr/bin/env python3
"""Section 1: inventory of the point cloud and the keyframe trajectory.

Loads both cloud formats, confirms they hold the same data, summarises the
trajectory, and renders top-down / oblique views plus a trajectory overlay.
"""

from __future__ import annotations

# `common` first: it pins OMP_NUM_THREADS before Open3D starts its OpenMP pool.
from common import (
    PCD_PATH, PLY_PATH, KFT_PATH, FIG_DIR,
    load_trajectory, estimate_up, dump_json,
)

import numpy as np  # noqa: E402
import open3d as o3d  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402


def cloud_summary(pcd, label):
    pts = np.asarray(pcd.points)
    aabb = pcd.get_axis_aligned_bounding_box()
    return {
        "label": label,
        "n_points": int(pts.shape[0]),
        "has_colors": bool(pcd.has_colors()),
        "has_normals": bool(pcd.has_normals()),
        "bbox_min": aabb.get_min_bound().tolist(),
        "bbox_max": aabb.get_max_bound().tolist(),
        "bbox_extent": aabb.get_extent().tolist(),
        "centroid": pts.mean(axis=0).tolist(),
    }


def gravity_frame(up):
    """Right-handed basis (e1, e2, up) with up as the third axis."""
    seed = np.array([1.0, 0.0, 0.0])
    if abs(float(seed @ up)) > 0.9:
        seed = np.array([0.0, 0.0, 1.0])
    e1 = seed - (seed @ up) * up
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(up, e1)
    return np.column_stack([e1, e2, up])          # world -> gravity frame is B.T


def robust_limits(pts_g, lo=0.5, hi=99.5, pad=0.15):
    """Percentile box, so a handful of far outliers cannot shrink the render."""
    a = np.percentile(pts_g, lo, axis=0)
    b = np.percentile(pts_g, hi, axis=0)
    c = (a + b) / 2.0
    r = float((b - a).max()) / 2.0 + pad
    return c - r, c + r


def render_scatter(pts_g, traj_g, path, elev, azim, title, overlay=False):
    lo, hi = robust_limits(pts_g)
    keep = np.all((pts_g >= lo) & (pts_g <= hi), axis=1)
    shown, hidden = pts_g[keep], int((~keep).sum())

    fig = plt.figure(figsize=(9, 7.5), dpi=140)
    ax = fig.add_subplot(111, projection="3d")
    ax.scatter(shown[:, 0], shown[:, 1], shown[:, 2], c=shown[:, 2],
               cmap="viridis", s=1.2, linewidths=0, alpha=0.8)
    if overlay:
        ax.plot(traj_g[:, 0], traj_g[:, 1], traj_g[:, 2],
                color="crimson", linewidth=1.8, label="keyframe trajectory")
        ax.scatter(*traj_g[0], color="lime", s=70, marker="o", edgecolors="k",
                   linewidths=0.6, label="start", depthshade=False)
        ax.scatter(*traj_g[-1], color="red", s=70, marker="X", edgecolors="k",
                   linewidths=0.6, label="end", depthshade=False)
        ax.legend(loc="upper right", fontsize=8)
    ax.view_init(elev=elev, azim=azim)
    ax.set_xlabel("horizontal 1 [m]")
    ax.set_ylabel("horizontal 2 [m]")
    ax.set_zlabel("up [m]")
    sub = f"  ({hidden} of {len(pts_g)} points outside the 0.5-99.5 percentile box)"
    ax.set_title(title + ("\n" + sub if hidden else ""), fontsize=11)
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_zlim(lo[2], hi[2])
    ax.set_box_aspect((1, 1, 1))
    fig.tight_layout()
    fig.savefig(path, bbox_inches="tight")
    plt.close(fig)


def main():
    pcd = o3d.io.read_point_cloud(PCD_PATH)
    ply = o3d.io.read_point_cloud(PLY_PATH)

    s_pcd = cloud_summary(pcd, "pcd")
    s_ply = cloud_summary(ply, "ply")

    a = np.asarray(pcd.points)
    b = np.asarray(ply.points)
    same_shape = a.shape == b.shape
    max_abs_diff = float(np.abs(a - b).max()) if same_shape else None
    identical = bool(same_shape and max_abs_diff is not None and max_abs_diff < 1e-5)

    colors = np.asarray(ply.colors)
    color_note = "no color channel"
    if colors.size:
        uniq = np.unique(np.round(colors, 4), axis=0)
        color_note = (
            f"{uniq.shape[0]} unique RGB value(s); "
            f"first = {np.round(uniq[0] * 255).astype(int).tolist()}"
        )

    # ---------------- trajectory
    traj = load_trajectory(KFT_PATH)
    t = traj[:, 0]
    xyz = traj[:, 1:4]
    steps = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    dts = np.diff(t)
    up = estimate_up(traj)

    traj_summary = {
        "path": KFT_PATH,
        "n_keyframes": int(traj.shape[0]),
        "t_start": float(t[0]),
        "t_end": float(t[-1]),
        "duration_s": float(t[-1] - t[0]),
        "path_length_m": float(steps.sum()),
        "start_to_end_m": float(np.linalg.norm(xyz[-1] - xyz[0])),
        "mean_spacing_m": float(steps.mean()),
        "median_spacing_m": float(np.median(steps)),
        "max_spacing_m": float(steps.max()),
        "min_spacing_m": float(steps.min()),
        "mean_dt_s": float(dts.mean()),
        "max_dt_s": float(dts.max()),
        "bbox_extent_m": (xyz.max(axis=0) - xyz.min(axis=0)).tolist(),
        "estimated_up_world": up.tolist(),
    }

    # ---------------- renders, in a gravity-aligned frame so 'up' is the plot z
    B = gravity_frame(up)
    pts_g = a @ B
    traj_g = xyz @ B

    render_scatter(pts_g, traj_g, f"{FIG_DIR}/01_cloud_topdown.png",
                   elev=89, azim=-90,
                   title="Map points, top-down (viewed along the gravity axis)")
    render_scatter(pts_g, traj_g, f"{FIG_DIR}/02_cloud_oblique_a.png",
                   elev=22, azim=-60, title="Map points, oblique view A")
    render_scatter(pts_g, traj_g, f"{FIG_DIR}/03_cloud_oblique_b.png",
                   elev=18, azim=120, title="Map points, oblique view B")
    render_scatter(pts_g, traj_g, f"{FIG_DIR}/04_trajectory_overlay.png",
                   elev=26, azim=-70,
                   title="Keyframe trajectory over the map point cloud", overlay=True)

    # Flat orthographic footprint, easier to read than any 3D projection.
    lo, hi = robust_limits(pts_g)
    fig, ax = plt.subplots(figsize=(8, 8), dpi=140)
    sc = ax.scatter(pts_g[:, 0], pts_g[:, 1], s=1.2, c=pts_g[:, 2],
                    cmap="viridis", linewidths=0, alpha=0.75)
    fig.colorbar(sc, ax=ax, label="height above the map origin [m]", shrink=0.8)
    ax.plot(traj_g[:, 0], traj_g[:, 1], color="crimson", lw=1.6, label="trajectory")
    ax.scatter([traj_g[0, 0]], [traj_g[0, 1]], color="lime", s=80,
               edgecolors="k", zorder=5, label="start")
    ax.scatter([traj_g[-1, 0]], [traj_g[-1, 1]], color="red", s=80, marker="X",
               edgecolors="k", zorder=5, label="end")
    ax.set_aspect("equal")
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[1], hi[1])
    ax.set_xlabel("horizontal 1 [m]")
    ax.set_ylabel("horizontal 2 [m]")
    ax.set_title("Room footprint: map points projected onto the horizontal plane")
    ax.grid(alpha=0.25)
    ax.legend(fontsize=9, loc="upper right")
    fig.tight_layout()
    fig.savefig(f"{FIG_DIR}/05_footprint.png", bbox_inches="tight")
    plt.close(fig)

    # Elevation view, to show floor / ceiling separation at a glance.
    fig, ax = plt.subplots(figsize=(9, 5.5), dpi=140)
    ax.scatter(pts_g[:, 0], pts_g[:, 2], s=1.2, c=pts_g[:, 1], cmap="plasma",
               linewidths=0, alpha=0.75)
    ax.plot(traj_g[:, 0], traj_g[:, 2], color="crimson", lw=1.6, label="trajectory")
    ax.set_aspect("equal")
    ax.set_xlim(lo[0], hi[0])
    ax.set_ylim(lo[2], hi[2])
    ax.set_xlabel("horizontal 1 [m]")
    ax.set_ylabel("up [m]")
    ax.set_title("Elevation view: map points against the gravity axis")
    ax.grid(alpha=0.25)
    ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(f"{FIG_DIR}/06_elevation.png", bbox_inches="tight")
    plt.close(fig)

    out = {
        "open3d_version": o3d.__version__,
        "pcd": s_pcd,
        "ply": s_ply,
        "formats_match": {
            "same_point_count": bool(same_shape),
            "max_abs_coordinate_difference_m": max_abs_diff,
            "identical": identical,
        },
        "ply_color_note": color_note,
        "trajectory": traj_summary,
    }
    dump_json("01_inventory.json", out)
    print(__import__("json").dumps(out, indent=2, default=float))


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
"""Section 2: planar residual analysis.

RANSAC hypothesis (0.02 m, 1000 iterations) -> guards -> total-least-squares
refit of the retained inliers -> signed orthogonal residuals. See planes.py for
why the guards are needed on a sparse map cloud.

Also produces the residual-versus-range study: for every inlier, the distance
to the nearest keyframe pose, binned, against RMS residual in that bin.
"""

from __future__ import annotations

import os

# `common` first: it pins OMP_NUM_THREADS before Open3D starts its OpenMP pool.
from common import (
    PCD_PATH, FIG_DIR, DATA_DIR, RANSAC_DIST, RANSAC_ITERS, RANSAC_N,
    load_trajectory, estimate_up, dump_json,
)
import planes as P  # noqa: E402

import numpy as np  # noqa: E402
import open3d as o3d  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

RANGE_BIN_EDGES = np.array([0.0, 0.5, 0.75, 1.0, 1.25, 1.5, 2.0, 3.0, 6.0])
MIN_BIN_COUNT = 25
N_RANGE_QUANTILES = 5


def surface_names(cands):
    """V1.. for vertical, H1.. for horizontal, O1.. for oblique, best RMS first."""
    counters = {"vertical": 0, "horizontal": 0, "oblique": 0}
    prefix = {"vertical": "V", "horizontal": "H", "oblique": "O"}
    names = {}
    for c in cands:
        if not c["accepted"]:
            continue
        counters[c["orientation"]] += 1
        names[c["index"]] = f"{prefix[c['orientation']]}{counters[c['orientation']]}"
    return names


def main():
    pts = np.asarray(o3d.io.read_point_cloud(PCD_PATH).points)
    traj = load_trajectory()
    poses = traj[:, 1:4]
    up = estimate_up(traj)

    e1 = np.array([1.0, 0.0, 0.0])
    e1 -= (e1 @ up) * up
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(up, e1)

    cands, _ = P.extract_planes(pts, up)
    names = surface_names(cands)
    tree = cKDTree(poses)

    records = []
    for c in cands:
        rng, _ = tree.query(pts[c["indices"]])
        res = c["residuals_mm"]
        az = float(np.degrees(np.arctan2(c["normal"] @ e2, c["normal"] @ e1)) % 180.0)
        rec = {
            "id": c["index"],
            "name": names.get(c["index"], f"rejected-{c['index']}"),
            "accepted": c["accepted"],
            "component": c["component"],
            "orientation": c["orientation"],
            "azimuth_deg": az,
            "tilt_from_up_deg": float(np.degrees(np.arccos(
                np.clip(abs(c["normal"] @ up), -1, 1)))),
            "normal": [float(v) for v in c["normal"]],
            "d": float(c["d"]),
            "equation": ("{:+.6f}x {:+.6f}y {:+.6f}z {:+.6f} = 0"
                         .format(*c["normal"], c["d"])),
            "ransac_normal": [float(v) for v in c["ransac_normal"]],
            "ransac_d": float(c["ransac_d"]),
            "ransac_vs_tls_deg": float(np.degrees(np.arccos(np.clip(
                abs(float(np.dot(c["normal"], c["ransac_normal"]))), -1, 1)))),
            "ransac_vs_tls_offset_mm": float(abs(c["d"] - c["ransac_d"]) * 1000.0),
            "n_raw_ransac_inliers": c["n_raw_inliers"],
            "n_inliers": c["n_inliers"],
            "rms_mm": c["rms_mm"],
            "mean_abs_mm": c["mad_mm"],
            "std_mm": c["std_mm"],
            "p95_abs_mm": c["p95_mm"],
            "max_abs_mm": c["max_mm"],
            "degeneracy_ratio": c["degeneracy_ratio"],
            "frac_within_half_threshold": float((np.abs(res) < 10.0).mean()),
            "extent_m": [float(v) for v in c["extent_m"]],
            "area_proxy_m2": float(c["extent_m"][0] * c["extent_m"][1]),
            "centroid": [float(v) for v in c["centroid"]],
            "height_along_up_m": c["height_along_up"],
            "range_m": {
                "min": float(rng.min()), "median": float(np.median(rng)),
                "mean": float(rng.mean()), "max": float(rng.max()),
            },
        }
        records.append(rec)
        c["range"] = rng

    accepted = [c for c in cands if c["accepted"]]

    # ---------------- per-surface residual histograms
    if accepted:
        ncol = 3
        nrow = int(np.ceil(len(accepted) / ncol))
        fig, axes = plt.subplots(nrow, ncol, figsize=(4.6 * ncol, 3.4 * nrow), dpi=140)
        axes = np.atleast_1d(axes).ravel()
        for ax, c in zip(axes, accepted):
            r = c["residuals_mm"]
            ax.hist(r, bins=40, range=(-20, 20), color="#3b6ea5", edgecolor="none")
            ax.axvline(0, color="k", lw=0.8)
            ax.set_title(
                f"{names[c['index']]}  ({c['orientation']}, n={c['n_inliers']})\n"
                f"RMS {c['rms_mm']:.1f} mm, p95 {c['p95_mm']:.1f} mm", fontsize=9)
            ax.set_xlabel("signed orthogonal residual [mm]")
            ax.set_ylabel("points")
            ax.tick_params(labelsize=8)
        for ax in axes[len(accepted):]:
            ax.axis("off")
        fig.suptitle("Signed residuals to the total-least-squares plane, per surface",
                     fontsize=12)
        fig.tight_layout(rect=(0, 0, 1, 0.97))
        fig.savefig(f"{FIG_DIR}/07_residual_histograms.png", bbox_inches="tight")
        plt.close(fig)

    # ---------------- residual versus range
    #
    # Each surface covers only a narrow band of ranges, so a single pooled
    # curve would mostly encode which surface a point belongs to. Per-surface
    # curves use quantile bins over that surface's own range span; the pooled
    # curve uses fixed edges and is reported with that confound stated.
    range_tables = {}
    per_surface_trend = {}
    fig, ax = plt.subplots(figsize=(9.5, 5.8), dpi=140)
    pooled_r, pooled_res, pooled_dev = [], [], []
    for c in accepted:
        rng, res = c["range"], c["residuals_mm"]
        pooled_r.append(rng)
        pooled_res.append(res)
        pooled_dev.append(np.abs(res) - np.abs(res).mean())

        edges = np.quantile(rng, np.linspace(0, 1, N_RANGE_QUANTILES + 1))
        edges[-1] += 1e-9
        xs, ys, ns = [], [], []
        for lo, hi in zip(edges[:-1], edges[1:]):
            if hi <= lo:
                continue
            m = (rng >= lo) & (rng < hi)
            if m.sum() < MIN_BIN_COUNT:
                continue
            xs.append(float(rng[m].mean()))
            ys.append(float(np.sqrt((res[m] ** 2).mean())))
            ns.append(int(m.sum()))
        range_tables[names[c["index"]]] = {
            "range_m": xs, "rms_mm": ys, "n": ns,
            "range_span_m": float(rng.max() - rng.min())}
        if rng.std() > 1e-6:
            sl, _ = np.polyfit(rng, np.abs(res), 1)
            per_surface_trend[names[c["index"]]] = {
                "slope_mm_per_m": float(sl),
                "pearson_r": float(np.corrcoef(rng, np.abs(res))[0, 1]),
                "range_span_m": float(rng.max() - rng.min()),
                "n": int(len(rng)),
            }
        if xs:
            ax.plot(xs, ys, "o-", ms=4.5, lw=1.3, alpha=0.85,
                    label=f"{names[c['index']]} (n={c['n_inliers']}, "
                          f"{rng.min():.2f}-{rng.max():.2f} m)")

    pr = np.concatenate(pooled_r) if pooled_r else np.array([])
    pres = np.concatenate(pooled_res) if pooled_res else np.array([])
    pdev = np.concatenate(pooled_dev) if pooled_dev else np.array([])
    px, py, pn = [], [], []
    for lo, hi in zip(RANGE_BIN_EDGES[:-1], RANGE_BIN_EDGES[1:]):
        m = (pr >= lo) & (pr < hi)
        if m.sum() < MIN_BIN_COUNT:
            continue
        px.append(float(pr[m].mean()))
        py.append(float(np.sqrt((pres[m] ** 2).mean())))
        pn.append(int(m.sum()))
    if px:
        ax.plot(px, py, "s--", color="k", ms=7, lw=2.0,
                label="all surfaces pooled (confounded by surface)")

    trend = None
    if len(pr) > 50:
        sl, ic = np.polyfit(pr, np.abs(pres), 1)
        # Within-surface trend: remove each surface's own mean |residual|, so
        # the slope reflects range and not which surface a point sits on.
        slw, _ = np.polyfit(pr, pdev, 1)
        trend = {
            "pooled_slope_mm_per_m": float(sl),
            "pooled_intercept_mm": float(ic),
            "pooled_pearson_r": float(np.corrcoef(pr, np.abs(pres))[0, 1]),
            "within_surface_slope_mm_per_m": float(slw),
            "within_surface_pearson_r": float(np.corrcoef(pr, pdev)[0, 1]),
            "n": int(len(pr)),
            "range_min_m": float(pr.min()),
            "range_max_m": float(pr.max()),
        }

    ax.set_xlabel("range from the nearest keyframe pose [m]")
    ax.set_ylabel("RMS residual in bin [mm]")
    ax.set_title("Planar residual against range from the camera path")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(f"{FIG_DIR}/08_residual_vs_range.png", bbox_inches="tight")
    plt.close(fig)

    range_tables["pooled"] = {"range_m": px, "rms_mm": py, "n": pn}

    # ---------------- where the surfaces are
    B = np.column_stack([e1, e2, up])
    g = pts @ B
    tg = poses @ B
    lo = np.percentile(g, 0.5, axis=0) - 0.2
    hi = np.percentile(g, 99.5, axis=0) + 0.2

    fig, axes = plt.subplots(2, 1, figsize=(10, 13), dpi=140)
    for ax, (i, j, xl, yl, ttl) in zip(axes, [
            (0, 1, "horizontal 1 [m]", "horizontal 2 [m]", "top-down"),
            (0, 2, "horizontal 1 [m]", "up [m]", "elevation")]):
        ax.scatter(g[:, i], g[:, j], s=1.2, c="0.82", linewidths=0)
        for c in accepted:
            ii = c["indices"]
            ax.scatter(g[ii, i], g[ii, j], s=5.0, linewidths=0,
                       label=f"{names[c['index']]} n={c['n_inliers']} "
                             f"rms={c['rms_mm']:.1f} mm")
        ax.plot(tg[:, i], tg[:, j], color="crimson", lw=1.3, label="trajectory")
        ax.set_aspect("equal")
        ax.set_xlim(lo[i], hi[i])
        ax.set_ylim(lo[j], hi[j])
        ax.set_xlabel(xl)
        ax.set_ylabel(yl)
        ax.set_title(f"Segmented surfaces, {ttl}")
        ax.grid(alpha=0.25)
    axes[0].legend(fontsize=8, loc="upper right")
    fig.tight_layout()
    fig.savefig(f"{FIG_DIR}/09_segmented_surfaces.png", bbox_inches="tight")
    plt.close(fig)

    out = {
        "ransac": {"distance_threshold_m": RANSAC_DIST, "n_points": RANSAC_N,
                   "num_iterations": RANSAC_ITERS,
                   "degenerate_rms_mm": P.DEGENERATE_RMS_MM,
                   "accept_rms_mm": P.ACCEPT_RMS_FRACTION * P.DEGENERATE_RMS_MM,
                   "component_eps_m": P.COMPONENT_EPS,
                   "inlier_eps_m": P.INLIER_EPS,
                   "normal_agreement_deg": P.NORMAL_AGREE_DEG,
                   "min_inliers": P.MIN_PLANE_INLIERS},
        "estimated_up": up.tolist(),
        "surfaces": records,
        "n_accepted": len(accepted),
        "residual_vs_range": range_tables,
        "range_trend": trend,
        "per_surface_range_trend": per_surface_trend,
        "range_bin_edges_m": RANGE_BIN_EDGES.tolist(),
    }
    dump_json("02_planes.json", out)

    # Persist inlier index sets so later stages reuse the same segmentation.
    np.savez(os.path.join(DATA_DIR, "02_plane_inliers.npz"),
             **{names[c["index"]]: c["indices"] for c in accepted})

    print(f"accepted surfaces: {len(accepted)} / {len(cands)} candidates")
    for r in records:
        print(f"  {r['name']:>12}  {r['orientation']:<10} n={r['n_inliers']:<5} "
              f"rms={r['rms_mm']:5.1f}mm  p95={r['p95_abs_mm']:5.1f}mm  "
              f"ratio={r['degeneracy_ratio']:.2f}  accepted={r['accepted']}")
    if trend:
        print("range trend:", trend)


if __name__ == "__main__":
    main()

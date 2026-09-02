#!/usr/bin/env python3
"""Section 4: structural consistency.

Two independent references are available for this run:

* Gravity, estimated from the keyframe orientations rather than from the map
  surfaces, so the deviation of each surface from vertical / horizontal is a
  check against something the surfaces did not determine.
* Mutual perpendicularity of built structure.

Also reports the start-to-end position gap of the keyframe trajectory.
"""

from __future__ import annotations

import itertools

from common import (
    KFT_PATH, DATA_DIR, FIG_DIR,
    load_trajectory, estimate_up, angle_between, dump_json, load_json,
)

import numpy as np  # noqa: E402
import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# A pair is called "plausibly perpendicular structure" only when the measured
# angle is close enough to 90 deg that construction tolerance can explain it.
PERPENDICULAR_FLAG_DEG = 10.0
PARALLEL_FLAG_DEG = 10.0


def main():
    planes = load_json("02_planes.json")
    surfaces = [s for s in planes["surfaces"] if s["accepted"]]
    up = np.asarray(planes["estimated_up"])

    traj = load_trajectory(KFT_PATH)
    xyz = traj[:, 1:4]

    # ---------------- 4a. against gravity
    gravity_rows = []
    for s in surfaces:
        n = np.asarray(s["normal"])
        tilt = float(np.degrees(np.arccos(np.clip(abs(n @ up), 0.0, 1.0))))
        gravity_rows.append({
            "name": s["name"],
            "orientation": s["orientation"],
            "n_inliers": s["n_inliers"],
            "tilt_of_normal_from_gravity_deg": tilt,
            "deviation_from_vertical_deg": abs(90.0 - tilt),
            "deviation_from_horizontal_deg": tilt,
        })

    # ---------------- 4b. pairwise angles
    pair_rows = []
    for a, b in itertools.combinations(surfaces, 2):
        na, nb = np.asarray(a["normal"]), np.asarray(b["normal"])
        ang = angle_between(na, nb)
        sep = float(abs((np.asarray(b["centroid"]) - np.asarray(a["centroid"])) @ na))
        pair_rows.append({
            "pair": f"{a['name']}-{b['name']}",
            "angle_deg": ang,
            "deviation_from_90_deg": abs(90.0 - ang),
            "deviation_from_0_deg": ang,
            "plausibly_perpendicular": bool(abs(90.0 - ang) <= PERPENDICULAR_FLAG_DEG),
            "plausibly_parallel": bool(ang <= PARALLEL_FLAG_DEG),
            "normal_separation_m": sep,
            "types": f"{a['orientation']}/{b['orientation']}",
        })
    pair_rows.sort(key=lambda r: r["deviation_from_90_deg"])

    perp = [r for r in pair_rows if r["plausibly_perpendicular"]]
    par = [r for r in pair_rows if r["plausibly_parallel"]]

    # ---------------- 4c. trajectory closure
    gap = float(np.linalg.norm(xyz[-1] - xyz[0]))
    d_from_start = np.linalg.norm(xyz - xyz[0], axis=1)
    closure = {
        "start_to_end_gap_m": gap,
        "path_length_m": float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum()),
        "max_distance_from_start_m": float(d_from_start.max()),
        "gap_as_fraction_of_max_excursion": float(gap / d_from_start.max()),
        "trajectory_bbox_extent_m": (xyz.max(axis=0) - xyz.min(axis=0)).tolist(),
        "loop_closure_from_run_log": None,
        "loop_closure_note": (
            "No ORB-SLAM3 console log was retained for this run, so whether a "
            "loop closure fired, and whether the gap below is pre- or "
            "post-closure, cannot be established. The reported gap is simply "
            "the distance between the first and last keyframe pose in the "
            "saved KeyFrameTrajectory file, which ORB-SLAM3 writes after its "
            "final optimisation."),
    }

    fig, ax = plt.subplots(figsize=(9, 4.5), dpi=140)
    t = traj[:, 0] - traj[0, 0]
    ax.plot(t, d_from_start, lw=1.4, color="#3b6ea5")
    ax.axhline(gap, color="crimson", ls="--", lw=1.2,
               label=f"start-to-end gap = {gap * 100:.1f} cm")
    ax.set_xlabel("time since first keyframe [s]")
    ax.set_ylabel("distance from the first keyframe [m]")
    ax.set_title("Camera excursion from its starting pose")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=9)
    fig.tight_layout()
    fig.savefig(f"{FIG_DIR}/10_excursion.png", bbox_inches="tight")
    plt.close(fig)

    out = {
        "orientation_tolerance_deg": 15.0,
        "against_gravity": gravity_rows,
        "pairwise": pair_rows,
        "n_plausibly_perpendicular_pairs": len(perp),
        "n_plausibly_parallel_pairs": len(par),
        "perpendicular_deviation_summary_deg": (
            {"mean": float(np.mean([r["deviation_from_90_deg"] for r in perp])),
             "max": float(np.max([r["deviation_from_90_deg"] for r in perp]))}
            if perp else None),
        "closure": closure,
    }
    dump_json("04_structure.json", out)

    print("deviation of each surface normal from the gravity axis:")
    for r in gravity_rows:
        print(f"  {r['name']:>3}  {r['orientation']:<10} "
              f"tilt={r['tilt_of_normal_from_gravity_deg']:5.1f} deg")
    print(f"\npairs within {PERPENDICULAR_FLAG_DEG:.0f} deg of perpendicular: {len(perp)}")
    for r in perp:
        print(f"  {r['pair']:>7}  {r['angle_deg']:5.1f} deg  "
              f"(dev {r['deviation_from_90_deg']:4.1f})  {r['types']}")
    print(f"\nstart-to-end gap: {gap * 100:.1f} cm  "
          f"(max excursion {d_from_start.max() * 100:.1f} cm)")
    print(f"written to {DATA_DIR}/04_structure.json")


if __name__ == "__main__":
    main()

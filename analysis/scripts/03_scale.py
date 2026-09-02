#!/usr/bin/env python3
"""Section 3: scale verification against tape-measured distances.

Requires `analysis/room_measurements.csv`, supplied by the operator, with the
columns the brief specifies:

    label, measured_m, description

and one optional extra column, `map_feature`, naming how the same distance is
to be recovered from the map. Without `map_feature` a row cannot be matched to
the cloud automatically and is reported as unmatched rather than guessed at.

Recognised `map_feature` recipes
--------------------------------
    plane_pair:A:B      perpendicular separation of two fitted planes,
                        measured as the mean signed distance of B's inliers to
                        A's total-least-squares plane. Preferred: it averages
                        over every inlier of both surfaces.
    extent:A            longer in-plane extent of surface A
    extent2:A           shorter in-plane extent of surface A
    span:up|h1|h2       span of the whole cloud along the gravity axis or
                        along one of the two horizontal axes
    points:x1,y1,z1|x2,y2,z2
                        Euclidean distance between two hand-picked map points.
                        Reported with a picking uncertainty taken from the
                        local point spacing at each end.

Run with no CSV present and the script writes
`analysis/room_measurements.template.csv`, pre-filled with every map-measurable
feature and its map value, so the operator only has to add tape numbers.
"""

from __future__ import annotations

import csv
import os

from common import (
    PCD_PATH, ANALYSIS_DIR, MEASUREMENTS_CSV, DATA_DIR,
    load_trajectory, estimate_up, dump_json, load_json,
)

import numpy as np  # noqa: E402
import open3d as o3d  # noqa: E402
from scipy.spatial import cKDTree  # noqa: E402

TEMPLATE_CSV = os.path.join(ANALYSIS_DIR, "room_measurements.template.csv")
PARALLEL_TOL_DEG = 12.0


class MapMeasurer:
    def __init__(self):
        self.pts = np.asarray(o3d.io.read_point_cloud(PCD_PATH).points)
        traj = load_trajectory()
        self.up = estimate_up(traj)
        e1 = np.array([1.0, 0.0, 0.0])
        e1 -= (e1 @ self.up) * self.up
        self.e1 = e1 / np.linalg.norm(e1)
        self.e2 = np.cross(self.up, self.e1)
        pj = load_json("02_planes.json")
        self.surfaces = {s["name"]: s for s in pj["surfaces"] if s["accepted"]}
        self.inliers = np.load(os.path.join(DATA_DIR, "02_plane_inliers.npz"))
        self.tree = cKDTree(self.pts)

    # -------------------------------------------------- recipes
    def plane_pair(self, a: str, b: str):
        sa, sb = self.surfaces[a], self.surfaces[b]
        na, da = np.asarray(sa["normal"]), sa["d"]
        nb = np.asarray(sb["normal"])
        ang = float(np.degrees(np.arccos(np.clip(abs(na @ nb), 0, 1))))
        if ang > PARALLEL_TOL_DEG:
            raise ValueError(
                f"{a} and {b} are {ang:.1f} deg apart, not parallel to within "
                f"{PARALLEL_TOL_DEG:.0f} deg; a plane-to-plane separation is "
                f"not meaningful for them")
        qb = self.pts[self.inliers[b]]
        signed = qb @ na + da
        return (float(abs(signed.mean())),
                {"method": "plane-to-plane",
                 "misalignment_deg": ang,
                 "n_points_averaged": int(len(self.inliers[a]) + len(qb)),
                 "spread_of_separation_mm": float(signed.std() * 1000.0),
                 "uncertainty_m": float(signed.std() / np.sqrt(len(qb)))})

    def extent(self, name: str, which: int):
        s = self.surfaces[name]
        v = sorted(s["extent_m"], reverse=True)[which]
        return (float(v),
                {"method": "in-plane extent of a fitted patch",
                 "n_points_averaged": s["n_inliers"],
                 "uncertainty_m": None,
                 "caveat": ("the extent is the span of the segmented inliers, "
                            "which reaches the physical edge of the surface "
                            "only where features were tracked all the way to "
                            "it; it is a lower bound on the true size")})

    def span(self, axis: str):
        ax = {"up": self.up, "h1": self.e1, "h2": self.e2}[axis]
        p = self.pts @ ax
        lo, hi = np.percentile(p, [0.5, 99.5])
        return (float(hi - lo),
                {"method": f"0.5-99.5 percentile span of the whole cloud along {axis}",
                 "n_points_averaged": int(len(p)),
                 "uncertainty_m": None,
                 "caveat": ("bounded by where map points happen to exist, not "
                            "by the physical surface, so it underestimates any "
                            "room dimension whose extremes were not mapped")})

    def points(self, spec: str):
        a, b = spec.split("|")
        pa = np.array([float(v) for v in a.split(",")])
        pb = np.array([float(v) for v in b.split(",")])
        da, _ = self.tree.query(pa, k=8)
        db, _ = self.tree.query(pb, k=8)
        unc = float(np.hypot(da.mean(), db.mean()))
        return (float(np.linalg.norm(pb - pa)),
                {"method": "hand-picked point pair",
                 "n_points_averaged": 2,
                 "uncertainty_m": unc,
                 "caveat": ("a point pick is not averaged over a surface; the "
                            "uncertainty quoted is the mean distance to the 8 "
                            "nearest map points at each end, which bounds how "
                            "precisely either end can be placed")})

    def measure(self, feature: str):
        f = feature.strip()
        if f.startswith("plane_pair:"):
            _, a, b = f.split(":")
            return self.plane_pair(a.strip(), b.strip())
        if f.startswith("extent2:"):
            return self.extent(f.split(":", 1)[1].strip(), 1)
        if f.startswith("extent:"):
            return self.extent(f.split(":", 1)[1].strip(), 0)
        if f.startswith("span:"):
            return self.span(f.split(":", 1)[1].strip())
        if f.startswith("points:"):
            return self.points(f.split(":", 1)[1].strip())
        raise ValueError(f"unrecognised map_feature recipe: {feature!r}")

    # -------------------------------------------------- template
    def catalogue(self):
        rows = []
        names = list(self.surfaces)
        for a in names:
            for w, tag in ((0, "extent"), (1, "extent2")):
                v, meta = self.extent(a, w)
                rows.append((f"{tag}:{a}", v,
                             f"{'longer' if w == 0 else 'shorter'} side of "
                             f"segmented {self.surfaces[a]['orientation']} "
                             f"surface {a} "
                             f"(n={self.surfaces[a]['n_inliers']}, centred at "
                             f"{np.round(self.surfaces[a]['centroid'], 2).tolist()})"))
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                try:
                    v, meta = self.plane_pair(a, b)
                except ValueError:
                    continue
                rows.append((f"plane_pair:{a}:{b}", v,
                             f"perpendicular separation of parallel surfaces "
                             f"{a} and {b} "
                             f"(misaligned {meta['misalignment_deg']:.1f} deg)"))
        for ax in ("up", "h1", "h2"):
            v, _ = self.span(ax)
            rows.append((f"span:{ax}", v, f"span of the mapped points along {ax}"))
        return rows


def main():
    mm = MapMeasurer()

    if not os.path.exists(MEASUREMENTS_CSV):
        with open(TEMPLATE_CSV, "w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(["label", "measured_m", "description", "map_feature",
                        "map_measured_m_preview"])
            for feature, value, desc in mm.catalogue():
                w.writerow(["", "", desc, feature, f"{value:.4f}"])
        result = {
            "status": "NOT RUN",
            "reason": (f"{MEASUREMENTS_CSV} does not exist. Section 3 requires "
                       f"tape-measured distances from the operator and cannot "
                       f"be substituted for."),
            "template_written": TEMPLATE_CSV,
            "n_template_rows": len(mm.catalogue()),
        }
        dump_json("03_scale.json", result)
        print("section 3 NOT RUN -", result["reason"])
        print("template written to", TEMPLATE_CSV)
        return

    with open(MEASUREMENTS_CSV, newline="") as fh:
        rows = list(csv.DictReader(fh))

    table, unmatched = [], []
    for r in rows:
        label = (r.get("label") or "").strip()
        if not label:
            continue
        try:
            tape = float(r["measured_m"])
        except (KeyError, TypeError, ValueError):
            unmatched.append({"label": label, "reason": "measured_m is not a number"})
            continue
        feature = (r.get("map_feature") or "").strip()
        if not feature:
            unmatched.append({
                "label": label,
                "reason": ("no map_feature recipe given, so the row cannot be "
                           "located in the cloud automatically")})
            continue
        try:
            value, meta = mm.measure(feature)
        except (ValueError, KeyError) as exc:
            unmatched.append({"label": label, "reason": str(exc)})
            continue
        err = value - tape
        table.append({
            "label": label,
            "description": (r.get("description") or "").strip(),
            "map_feature": feature,
            "tape_measured_m": tape,
            "map_measured_m": value,
            "error_m": err,
            "abs_error_m": abs(err),
            "percent_error": 100.0 * err / tape if tape else None,
            "abs_percent_error": abs(100.0 * err / tape) if tape else None,
            **meta,
        })

    summary = None
    if table:
        ape = [t["abs_percent_error"] for t in table if t["abs_percent_error"] is not None]
        pe = [t["percent_error"] for t in table if t["percent_error"] is not None]
        summary = {
            "n_features": len(table),
            "mean_absolute_percent_error": float(np.mean(ape)),
            "max_absolute_percent_error": float(np.max(ape)),
            "mean_signed_percent_error": float(np.mean(pe)),
            "mean_absolute_error_m": float(np.mean([t["abs_error_m"] for t in table])),
            "systematic_bias_note": (
                "A mean signed percent error well away from zero, with the "
                "same sign across most features, indicates a scale offset "
                "(depth factor or focal length) rather than drift. A mean "
                "signed error near zero with a large spread indicates drift "
                "or picking noise."),
        }

    result = {
        "status": "RUN" if table else "NOT RUN",
        "csv": MEASUREMENTS_CSV,
        "features": table,
        "unmatched": unmatched,
        "summary": summary,
    }
    dump_json("03_scale.json", result)

    if table:
        print(f"{'label':<24}{'tape [m]':>10}{'map [m]':>10}"
              f"{'err [m]':>10}{'err [%]':>10}")
        for t in table:
            print(f"{t['label']:<24}{t['tape_measured_m']:>10.3f}"
                  f"{t['map_measured_m']:>10.3f}{t['error_m']:>10.3f}"
                  f"{t['percent_error']:>10.2f}")
        print(f"\nMAPE {summary['mean_absolute_percent_error']:.2f} %   "
              f"mean signed {summary['mean_signed_percent_error']:+.2f} %")
    for u in unmatched:
        print("unmatched:", u["label"], "-", u["reason"])


if __name__ == "__main__":
    main()

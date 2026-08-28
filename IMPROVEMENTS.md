# Improvements to the ORB-SLAM3 ROS 2 integration

This document is **separate from `RESULTS.md` on purpose**. `RESULTS.md` is the untuned baseline the task brief asks for and must stay that way. This file records defects found in the integration, the fixes, and a re-run of the identical 5-runs-per-sequence protocol against the fixed build.

Nothing here tunes a parameter to flatter a number. No ORB extractor setting, playback rate, or threshold was changed. Every change is either a correctness fix or a refinement that uses no ground truth.


## Defect 1 — corrupted ORB descriptors on the monocular path (critical)

`Thirdparty/ORB_SLAM3/src/ORBextractor.cc` had been modified from upstream to compute descriptors in parallel across pyramid levels. That change made `desc` a **`rowRange` view of the output matrix** instead of a standalone buffer:

```cpp
Mat desc = descriptors.rowRange(vOffsets[level], vOffsets[level] + nkeypointsLevel);
computeDescriptors(workingMat, keypoints, desc, pattern);
```

The redistribution loop then runs `desc.row(i).copyTo(descriptors.row(stereoIndex))` — **source and destination are the same matrix**. On the monocular path `stereoIndex` counts *down* from `nkeypoints-1` while `i` counts *up*, so this is an in-place reversal with no temporary: it overwrites source rows before reading them and duplicates exactly half the descriptors.

RGB-D is unaffected because the two `Frame` constructors pass different lapping areas — RGB-D calls `ExtractORB(0, imGray, 0, 0)`, monocular calls `ExtractORB(0, imGray, 0, 1000)` (`Frame.cc:222` and `Frame.cc:311`). On a 640 px wide image every keypoint satisfies `x >= 0 && x <= 1000`, so monocular sends all keypoints down the `stereoIndex` branch, while RGB-D sends all of them down the `monoIndex` branch where source and destination indices coincide and the copy is a harmless self-copy.

Measured on a single fr1_desk frame, 1006 keypoints:

| Extractor | Lapping area | Unique descriptors | Duplicated |
|---|---|---|---|
| vendored (buggy) | `{0,0}` — RGB-D | 1006 / 1006 | 0 |
| vendored (buggy) | `{0,1000}` — monocular | **503 / 1006** | **503** |
| fixed | `{0,0}` — RGB-D | 1006 / 1006 | 0 |
| fixed | `{0,1000}` — monocular | **1006 / 1006** | **0** |

**Fix:** give each pyramid level its own descriptor buffer (`std::vector<cv::Mat> vDescLevel`). This removes the aliasing while **keeping the parallelism** the modification was written for — it is not a revert to upstream.

This was isolated by bisection: an offline driver calling `TrackMonocular()` directly from files, with no ROS layer at all, reproduced the failure identically, proving the defect was in the vendored ORB-SLAM3 core and not in the ROS wrapper.


## Defect 2 — `Shutdown()` did not wait for the mapping threads

The wait loop in `System::Shutdown()` ships commented out upstream, so `Shutdown()` returned while LocalMapping still held unprocessed keyframes and while a loop-closure Global BA was still running. The trajectory was then written from a map that was still being optimised, discarding the GBA result. Restored, with a 60 s timeout so a wedged thread cannot hang the process.


## Defect 3 — RELIABLE QoS undermined by a depth-2 writer history

`scripts/tum_publisher.py` advertised RELIABLE specifically so no frame would be dropped, but used `KEEP_LAST` with `depth=2`. RELIABLE only guarantees delivery of samples still held in the writer's history, so a third publish could evict a still-unacknowledged sample — the exact drop the setting was meant to prevent. Raised to 100. **Measured impact: none** — the tracker was already receiving 601 of 613 frames before the change, so this is a latent-correctness fix, not an accuracy one. It is recorded here rather than claimed as a win.


## Enhancement — final global bundle adjustment

ORB-SLAM3 only ever runs a full BA as part of loop closing, so a sequence that never closes a loop never receives any global refinement. Added `System::RunFinalGlobalBundleAdjustment()`, run after `Shutdown()` when the map is quiescent, writing optimised poses straight back into the keyframes and map points (`nLoopKF = GetOriginKF()->mnId` selects the direct-write branch in `Optimizer`). It uses **no ground truth**, so it is a refinement of the estimate rather than fitting to the benchmark. Disable with `ORB_SLAM3_FINAL_GBA=0`.


## Results — stock vs improved

Identical protocol: 5 runs per sequence per mode, repo-default playback rate, median reported, SE(3) alignment for RGB-D and Sim(3) for monocular.


### RGB-D

| Sequence | Stock median (m) | Improved median (m) | Change | ORB-SLAM2 paper (m) |
|---|---|---|---|---|
| freiburg1_xyz | 0.0137 | 0.0136 | -0.8% | not in Table III |
| freiburg1_desk | 0.0196 | 0.0201 | +2.6% | 0.016 |
| freiburg2_desk | 0.0194 | 0.0187 | -3.5% | 0.009 |
| freiburg3_long_office_household | 0.0103 | 0.0100 | -3.1% | 0.010 |
| freiburg3_nostructure_texture_near_withloop | 0.0200 | 0.0203 | +1.7% | 0.019 |

### Monocular

| Sequence | Stock median (m) | Improved median (m) | Change | ORB-SLAM2 paper (m) |
|---|---|---|---|---|
| freiburg1_xyz | n/a | 0.0099 | **failure → working** | not in Table III |
| freiburg1_desk | n/a | 0.0154 | **failure → working** | 0.016 |
| freiburg2_desk | n/a | 0.0063 | **failure → working** | 0.009 |
| freiburg3_long_office_household | n/a | 0.0106 | **failure → working** | 0.010 |
| freiburg3_nostructure_texture_near_withloop | n/a | 0.0144 | **failure → working** | 0.019 |

### Relative pose error (delta = 1 m), improved build

| Sequence | Mode | Runs | Median RPE RMSE (m) | Min | Max |
|---|---|---|---|---|---|
| freiburg3_long_office_household | RGB-D | 5 | 0.0118 | 0.0113 | 0.0122 |
| freiburg3_nostructure_texture_near_withloop | RGB-D | 5 | 0.0200 | 0.0179 | 0.0244 |
| freiburg3_long_office_household | Monocular | 5 | 0.0155 | 0.0140 | 0.0159 |
| freiburg3_nostructure_texture_near_withloop | Monocular | 5 | 0.0263 | 0.0132 | 0.3273 |

### Median keyframes produced

| Sequence | Mode | Stock | Improved |
|---|---|---|---|
| freiburg1_xyz | RGB-D | 72 | 71 |
| freiburg1_desk | RGB-D | 137 | 138 |
| freiburg2_desk | RGB-D | 268 | 273 |
| freiburg3_long_office_household | RGB-D | 308 | 305 |
| freiburg3_nostructure_texture_near_withloop | RGB-D | 56 | 61 |
| freiburg1_xyz | Monocular | 0 | 52 |
| freiburg1_desk | Monocular | 0 | 147 |
| freiburg2_desk | Monocular | 0 | 309 |
| freiburg3_long_office_household | Monocular | 0 | 347 |
| freiburg3_nostructure_texture_near_withloop | Monocular | 0 | 122 |

## Honest assessment

**RGB-D: no material change.** The medians move between -3.5% and +2.6%, which is inside the run-to-run spread of the baseline itself (e.g. freiburg1_desk ranged 0.0185-0.0211 across five stock runs). The final global bundle adjustment is therefore **not** a win for RGB-D, and is not claimed as one: ORB-SLAM3's local BA already keeps keyframe poses well optimised, so a further full BA has little left to recover. It is retained because it is correct, costs a few seconds, and matters more for sequences that never close a loop.

**Monocular: from total failure to working.** This is the real result. All five sequences now track end-to-end with zero map resets, and the medians land at or below the published ORB-SLAM2 RGB-D figures.

**Important caveat on comparing the two modes.** Monocular ATE is computed with **Sim(3)** alignment (7 DoF, scale solved for) while RGB-D uses **SE(3)** (6 DoF). The extra freedom lets Sim(3) absorb scale error, so a monocular ATE is *not* directly comparable to an RGB-D ATE, and the fact that monocular now scores better than RGB-D on several sequences is partly an artefact of that alignment difference rather than evidence that monocular is the more accurate sensor mode. The monocular-vs-published comparison carries the same caveat, since the ORB-SLAM2 Table III column is RGB-D.


## Open item — freiburg2_desk RGB-D

freiburg2_desk RGB-D remains roughly 2.1x the published ORB-SLAM2 figure (0.0187 vs 0.009), the only sequence not in family with the paper. Notably, **monocular on the same sequence reaches 0.0063**, better than the published RGB-D value, which points at something specific to the RGB-D depth path on freiburg2 rather than at the trajectory estimation generally. The ORB-SLAM2 authors note that *"depthmaps for freiburg2 sequences have a 4% scale bias, probably coming from miscalibration, that we have compensated in our runs"*; this repository's `config/rgb-d/TUM2.yaml` already carries that compensation as `RGBD.DepthMapFactor: 5208.0` (= 5000 / 0.96). The residual gap is **unresolved**. It was deliberately not closed by adjusting `DepthMapFactor`, since fitting that constant to reduce a benchmark number would be exactly the tuning the brief prohibits.


## Plots

- RGB-D, improved: `results_improved/plots/fr3_long_office_rgbd_run5_traj_trajectories.png`

- Monocular, improved: `results_improved/plots/fr3_long_office_mono_run2_traj_trajectories.png`

- RGB-D, stock baseline: `results/plots/fr3_long_office_rgbd_run4_traj_trajectories.png`


The stock build cannot produce a monocular plot, because it produces no monocular trajectory at all.


## Reproducing

Every change is in the working tree. To recover stock behaviour for the final BA alone, set `ORB_SLAM3_FINAL_GBA=0`. The descriptor fix and the `Shutdown()` wait are correctness fixes and are not switchable. Build with `MAKEFLAGS=-j4` (see `RESULTS.md`, note 7).

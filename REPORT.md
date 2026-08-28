# ORB-SLAM3 ROS 2 integration — project report

Benchmark evaluation of this ORB-SLAM3 ROS 2 wrapper against the TUM RGB-D
benchmark, the defects that evaluation exposed, and the fixes applied.

This document is the overview. Two companion documents hold the primary data:

| Document | Contents |
|---|---|
| [`RESULTS.md`](RESULTS.md) | The **untuned baseline**. Tables, methods paragraph, comparison against published values, caveats, and a note on what could not be run. Nothing in it was regenerated after the fixes. |
| [`IMPROVEMENTS.md`](IMPROVEMENTS.md) | Defects found, the fixes, and a re-run of the identical protocol against the fixed build. |

The separation is deliberate. `RESULTS.md` documents the repository as it stood,
and stays that way so it remains citable; `IMPROVEMENTS.md` documents what
changed and what that bought.

---

## 1. What the project is

`orbslam3` (package version 1.0.0) is a ROS 2 wrapper around ORB-SLAM3, exposing
the SLAM system as ROS nodes that consume `sensor_msgs/Image` topics. It targets
ROS 2 Jazzy on Ubuntu 24.04 and supports monocular, stereo, RGB-D and
stereo-inertial operation.

ORB-SLAM3 itself is **vendored in-tree** at `Thirdparty/ORB_SLAM3` rather than
consumed as an external dependency. It is v1.0, identified from the presence of
the `Settings` class and `File.version: "1.0"` in the config files; there is no
upstream version file. This vendoring matters: the repository carries local
modifications to the SLAM core, and one of them turned out to be the most
significant finding in this evaluation (§6.1).

---

## 2. Repository structure

```
ORB_SLAM3_ROS2/
├── CMakeLists.txt          builds DBoW2, g2o, ORB_SLAM3 as shared libs,
│                           then four node executables
├── package.xml             ament_cmake; rclcpp, sensor_msgs, cv_bridge,
│                           message_filters, Pangolin
├── src/
│   ├── monocular/          mono.cpp + monocular-slam-node.{hpp,cpp}
│   ├── rgbd/               rgbd.cpp + rgbd-slam-node.{hpp,cpp}
│   ├── stereo/             stereo.cpp + stereo-slam-node.{hpp,cpp}
│   └── stereo-inertial/    stereo-inertial.cpp + node
├── include/utility.hpp     QoS selection + timestamp conversion helpers
├── launch/
│   ├── tum3.launch.py      dataset playback + SLAM node (used for this work)
│   ├── d435i.launch.py     live RealSense D435i
│   └── {server,client}_controller.launch.py
├── config/                 per-sensor-mode camera intrinsics
│   ├── monocular/          TUM1/2/3, EuRoC, KITTI, RealSense
│   ├── rgb-d/              TUM1/2/3, RealSense; plus associations/
│   └── stereo/, *-inertial/
├── scripts/tum_publisher.py  TUM dataset playback publisher
├── vocabulary/ORBvoc.txt.tar.gz  ORB BoW vocabulary (auto-extracted on launch)
└── Thirdparty/ORB_SLAM3/   vendored SLAM core
    ├── src/, include/
    └── Thirdparty/         DBoW2, g2o, Sophus
```

Build products: `libDBoW2.so`, `libg2o.so`, `libORB_SLAM3.so`, and executables
`mono`, `rgbd`, `stereo`, `stereo-inertial`, plus `tum_publisher.py` installed
as a program.

---

## 3. How the integration works

### 3.1 Data flow

```
tum_publisher.py ──/camera            ──▶ mono   node ─┐
                 ├─/camera/rgb        ──▶            │
                 └─/camera/depth      ──▶ rgbd   node ─┴─▶ ORB_SLAM3::System
                                                              │
                                              SaveKeyFrameTrajectoryTUM()
                                                              ▼
                                         ~/ros2_ws/KFT/KeyFrameTrajectory_*.txt
```

### 3.2 The nodes

Both node types follow the same shape. The ROS callback converts the incoming
image via `cv_bridge`, clones it, and pushes it onto an internal queue; a
dedicated tracking thread pops from that queue and calls
`TrackMonocular()` / `TrackRGBD()`. Decoupling the callback from tracking keeps
the executor responsive while SLAM runs.

The queue is bounded at 2000 frames with source-dependent behaviour
(`utility.hpp`):

- **Dataset playback** (`ORB_SLAM3_QOS_RELIABLE=1`, set by `tum3.launch.py`):
  RELIABLE QoS, and the producer *blocks* when the queue is full — every frame
  matters.
- **Live camera**: `SensorDataQoS` (BEST_EFFORT, to match camera drivers, which
  a RELIABLE subscriber cannot receive from at all), dropping the oldest frame
  when full so the driver is never stalled.

RGB-D additionally uses a `message_filters` `ApproximateTime` synchroniser to
pair colour and depth messages.

### 3.3 Trajectory output

Both node destructors call `SaveKeyFrameTrajectoryTUM()`, writing to
`~/ros2_ws/KFT/KeyFrameTrajectory_%Y.%m.%d_%H.%M.txt`. Two consequences shaped
the harness:

1. **Output only happens on clean shutdown.** The destructor must run, so the
   node needs a SIGINT — killing it loses the trajectory entirely.
2. **Filenames collide at minute granularity.** Two runs finishing in the same
   minute overwrite each other. The harness claims each file by modification
   time and renames it immediately after every run.

### 3.4 Dataset playback

`scripts/tum_publisher.py` reads `rgb.txt`/`depth.txt`, associates colour to
depth by nearest timestamp within 20 ms (matching the default in TUM's own
`associate.py`), and republishes frames paced by *dataset* timestamps scaled by
`playback_rate`. Messages carry the original dataset timestamp, not wall time,
so SLAM sees the true capture cadence regardless of playback speed.

Worth noting: `config/rgb-d/associations/` exists but **is not used** by this ROS
path — the publisher does its own association. Association loss is negligible
(freiburg2_desk uses all 2965 frames).

### 3.5 Launch interface

```bash
# RGB-D
ros2 launch orbslam3 tum3.launch.py mode:=rgbd \
    dataset:=<path>/rgbd_dataset_freiburg1_desk \
    config:=<repo>/config/rgb-d/TUM1.yaml enable_viewer:=false

# Monocular
ros2 launch orbslam3 tum3.launch.py mode:=mono \
    dataset:=<path>/rgbd_dataset_freiburg1_desk \
    config:=<repo>/config/monocular/TUM1.yaml enable_viewer:=false
```

Key parameters, read from `tum3.launch.py` rather than assumed:

| Parameter | Default | Line |
|---|---|---|
| `playback_rate` | **0.5** (half speed) | `tum3.launch.py:87-91` |
| `startup_delay` | **8.0 s** (vocabulary load) | `tum3.launch.py:93-97` |
| `enable_viewer` | `true` | `tum3.launch.py:81-85` |

The launch file also auto-extracts `ORBvoc.txt` from the shipped tarball on first
run, and sets `ORB_SLAM3_QOS_RELIABLE=1` to select playback QoS.

---

## 4. Build

The workspace builds with `colcon` and needs one accommodation:

```bash
export MAKEFLAGS="-j4"
colcon build --symlink-install --packages-select orbslam3 --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/usr/local
```

Without `-j4` the build **OOM-kills `cc1plus`** on `LocalMapping.cc` and
`LoopClosing.cc`: colcon defaults to one compile job per core (16 on this
machine) and ORB-SLAM3's heavy `-O3` translation units need roughly 2–4 GB each,
which exceeds 15.5 GiB when run concurrently. No source change is required for
the build itself.

One further trap: a Python venv placed inside the workspace (e.g. for `evo`)
needs a `COLCON_IGNORE` marker, or colcon tries to identify it as a package and
fails during discovery.

---

## 5. Evaluation methodology

- **Sequences:** freiburg1_xyz, freiburg1_desk, freiburg2_desk,
  freiburg3_long_office_household, freiburg3_nostructure_texture_near_withloop.
- **Protocol:** 5 runs per sequence per mode. ORB-SLAM3 is multithreaded and
  non-deterministic, so one run is not a result. **Median** reported, never the
  best run.
- **Playback:** repo default `playback_rate:=0.5`, unchanged across every
  sequence and mode.
- **Alignment:** SE(3) Umeyama for RGB-D (`evo_ape -a`), because depth makes
  scale observable; **Sim(3)** for monocular (`evo_ape -as`), because scale is
  *not* observable and unaligned monocular numbers would be meaningless. This
  mirrors the ORB-SLAM3 paper's own stated protocol.
- **RPE:** `--delta 1 --delta_unit m` on the two freiburg3 sequences.
- **Tooling:** `evo` 1.37.0 in an isolated venv.
- **Machine:** AMD Ryzen 7 5800H, 8C/16T, 4.46 GHz max, 15.5 GiB RAM
  (16221532 kB), Ubuntu 24.04.4, ROS 2 Jazzy, GCC 13.3.0, OpenCV 4.6.0,
  Eigen 3.4.0.

Stereo was not run: the TUM RGB-D sequences are not stereo, and a real stereo
evaluation would need EuRoC.

---

## 6. Findings and improvements

### 6.1 Corrupted ORB descriptors on the monocular path (critical)

**Symptom.** Every monocular run on every sequence produced **zero keyframes**.
The tracker initialised, immediately failed with
`TRACK_REF_KF: Less than 15 matches!!`, reset the map, and repeated — 46 to 360
times per sequence — ending with an empty map. Reset counts were *bit-identical*
across all five runs of each sequence, so the failure was deterministic, not a
race.

**Isolation.** An offline driver calling `TrackMonocular()` directly from files
— no ROS, no publisher, no QoS, no `message_filters` — reproduced the failure
identically. That proved the defect was in the vendored SLAM core, not in the
ROS wrapper. Diffing the vendored tree against upstream ORB-SLAM3 v1.0 showed
only five modified files; bisecting them landed on `ORBextractor.cc`.

**Root cause.** The repository had parallelised ORB descriptor computation
across pyramid levels. In doing so it changed `desc` from a standalone buffer
into a **`rowRange` view of the output matrix**:

```cpp
Mat desc = descriptors.rowRange(vOffsets[level], vOffsets[level] + nkeypointsLevel);
computeDescriptors(workingMat, keypoints, desc, pattern);
```

The redistribution loop then runs
`desc.row(i).copyTo(descriptors.row(stereoIndex))` — **source and destination
are now the same matrix**. On the monocular path `stereoIndex` counts *down*
from `nkeypoints-1` while `i` counts *up*: an in-place reversal with no
temporary, overwriting source rows before reading them.

RGB-D is untouched because the two `Frame` constructors pass different lapping
areas — RGB-D calls `ExtractORB(0, imGray, 0, 0)` (`Frame.cc:222`), monocular
calls `ExtractORB(0, imGray, 0, 1000)` (`Frame.cc:311`). On a 640 px wide image
every keypoint satisfies `x >= 0 && x <= 1000`, so monocular sends all keypoints
down the corrupting `stereoIndex` branch while RGB-D sends all of them down the
`monoIndex` branch, where source and destination indices coincide and the copy
is a harmless self-copy.

Measured on one frame, 1006 keypoints:

| Extractor | Lapping area | Unique descriptors | Duplicated |
|---|---|---|---|
| vendored | `{0,0}` — RGB-D | 1006 / 1006 | 0 |
| vendored | `{0,1000}` — monocular | **503 / 1006** | **503** |
| fixed | `{0,1000}` — monocular | **1006 / 1006** | **0** |

With half the descriptors duplicated, BoW matching could not find 15
correspondences between consecutive frames, so tracking died immediately after
every initialisation.

**Fix.** Give each pyramid level its own descriptor buffer
(`std::vector<cv::Mat> vDescLevel`). This removes the aliasing while **keeping
the parallelism** the modification was written for — it is not a revert.

### 6.2 `Shutdown()` did not wait for the mapping threads

The wait loop in `System::Shutdown()` ships commented out upstream, so
`Shutdown()` returned while LocalMapping still held unprocessed keyframes and
while a loop-closure Global BA was still in flight. The trajectory was then
written from a map still being optimised, discarding the GBA result. Restored,
bounded by a 60 s timeout so a wedged thread cannot hang the process.

### 6.3 RELIABLE QoS undermined by a depth-2 writer history

`tum_publisher.py` advertised RELIABLE specifically to prevent frame drops, but
used `KEEP_LAST` with `depth=2`. RELIABLE only guarantees delivery of samples
still held in the writer's history, so a third publish can evict a
still-unacknowledged sample — precisely the drop it was meant to prevent. Raised
to 100.

**Measured impact: none.** The tracker was already receiving 601 of 613 frames
before the change. This is recorded as a latent-correctness fix, not claimed as
an accuracy win.

### 6.4 Final global bundle adjustment (enhancement)

ORB-SLAM3 only ever runs a full BA as part of loop closing, so a sequence that
never closes a loop never receives any global refinement. Added
`System::RunFinalGlobalBundleAdjustment()`, run after `Shutdown()` when the map
is quiescent, writing optimised poses directly back into keyframes and map
points (`nLoopKF = GetOriginKF()->mnId` selects the direct-write branch in
`Optimizer`). It uses **no ground truth**. Disable with
`ORB_SLAM3_FINAL_GBA=0`.

---

## 7. Results

### 7.1 RGB-D — baseline vs improved, against published values

| Sequence | Baseline median | Improved median | ORB-SLAM2 Table III | Baseline ratio |
|---|---|---|---|---|
| freiburg1_xyz | 0.0137 | 0.0136 | not in table | — |
| freiburg1_desk | 0.0196 | 0.0201 | 0.016 | 1.23× |
| freiburg2_desk | 0.0194 | 0.0187 | 0.009 | 2.15× |
| freiburg3_long_office_household | 0.0103 | 0.0100 | 0.010 | **1.03×** |
| freiburg3_nostructure_texture_near | 0.0200 | 0.0203 | 0.019 | **1.05×** |

All ATE RMSE in metres. Tracking was **never lost** on any of the 25 baseline
RGB-D runs, including the low-texture sequence the brief expected to degrade.

### 7.2 Monocular — baseline vs improved

| Sequence | Baseline | Improved median | Min | Max |
|---|---|---|---|---|
| freiburg1_xyz | **0 keyframes** | 0.0099 | 0.0085 | 0.0105 |
| freiburg1_desk | **0 keyframes** | 0.0154 | 0.0147 | 0.0477 |
| freiburg2_desk | **0 keyframes** | 0.0063 | 0.0061 | 0.0068 |
| freiburg3_long_office_household | **0 keyframes** | 0.0106 | 0.0095 | 0.0122 |
| freiburg3_nostructure_texture_near | **0 keyframes** | 0.0144 | 0.0113 | 1.2689 |

Zero map resets on every improved monocular run, down from 46–360 per run.

### 7.3 Relative pose error (δ = 1 m, improved build)

| Sequence | Mode | Median | Min | Max |
|---|---|---|---|---|
| freiburg3_long_office_household | RGB-D | 0.0118 | 0.0113 | 0.0122 |
| freiburg3_nostructure_texture_near | RGB-D | 0.0200 | 0.0179 | 0.0244 |
| freiburg3_long_office_household | Monocular | 0.0155 | 0.0140 | 0.0159 |
| freiburg3_nostructure_texture_near | Monocular | 0.0263 | 0.0132 | 0.3273 |

### 7.4 Comparison baseline

The ORB-SLAM3 paper (Campos et al., IEEE T-RO 2021, arXiv:2007.11898v2) reports
**no TUM RGB-D results** — its Section VII covers EuRoC and TUM-VI only, verified
in the paper text. The comparison is therefore against **ORB-SLAM2**
(Mur-Artal & Tardós, IEEE T-RO 2017, arXiv:1610.06475v2), **Table III**,
*"TUM RGB-D DATASET. COMPARISON OF TRANSLATION RMSE (m)"*.

Their protocol matches ours exactly — *"we run each sequence 5 times and show
median results"* — on *"an Intel Core i7-4790 desktop computer with 16Gb RAM"*.

---

## 8. Honest assessment

**RGB-D did not improve.** The medians move between −3.5% and +2.6%, inside the
baseline's own run-to-run spread (freiburg1_desk alone ranged 0.0185–0.0211
across five stock runs). The final global BA is **not** a win for RGB-D and is
not claimed as one — ORB-SLAM3's local BA already keeps keyframe poses well
optimised. It is retained because it is correct, cheap, and matters more for
sequences that never close a loop.

**The monocular fix is the real result** — a mode that produced nothing at all
now tracks all five sequences end-to-end with no map resets.

**Monocular ATE is not comparable to RGB-D ATE.** Monocular uses Sim(3)
alignment (7 DoF, scale solved for); RGB-D uses SE(3) (6 DoF). The extra freedom
lets Sim(3) absorb scale error, so monocular scoring better than RGB-D on
several sequences is partly an artefact of alignment, not evidence that
monocular is the more accurate mode. The same caveat applies to comparing
monocular against the ORB-SLAM2 column, which is RGB-D.

**Monocular is less robust than its medians suggest.** Two runs degraded badly
(freiburg1_desk max 0.0477, freiburg3_nostructure max 1.2689) — which is exactly
why the protocol reports medians over five runs rather than single runs.

**Open item — freiburg2_desk RGB-D.** It remains ~2.1× the published figure
(0.0187 vs 0.009), the only sequence out of family. Monocular on the *same*
sequence reaches 0.0063, better than the published RGB-D value, which points at
something specific to the RGB-D depth path on freiburg2. The ORB-SLAM2 authors
note a 4% freiburg2 depthmap scale bias they compensated; this repository's
`config/rgb-d/TUM2.yaml` already carries that compensation as
`RGBD.DepthMapFactor: 5208.0` (= 5000 / 0.96). The residual gap is
**unresolved**, and was deliberately not closed by adjusting `DepthMapFactor`,
since fitting that constant to a benchmark number would be tuning.

**Scope of the claim.** This is a sanity check that the integration behaves like
the system it wraps — not a reproduction (ORB-SLAM3 v1.0 vs published
ORB-SLAM2), and not a novel benchmark contribution. Third-party ORB-SLAM3
TUM RGB-D evaluations do exist; no claim of priority is made.

---

## 9. Changes made

| File | Change |
|---|---|
| `Thirdparty/ORB_SLAM3/src/ORBextractor.cc` | Per-level descriptor buffers; removes aliasing, keeps parallelism (§6.1) |
| `Thirdparty/ORB_SLAM3/src/System.cc` | `Shutdown()` waits for mapping threads; adds `RunFinalGlobalBundleAdjustment()`; includes `Optimizer.h` |
| `Thirdparty/ORB_SLAM3/include/System.h` | Declares `RunFinalGlobalBundleAdjustment()` |
| `src/rgbd/rgbd-slam-node.cpp` | Final GBA before saving trajectory |
| `src/monocular/monocular-slam-node.cpp` | Final GBA before saving trajectory |
| `scripts/tum_publisher.py` | Writer history depth 2 → 100 |

129 insertions, 28 deletions across six files. No parameter, threshold, playback
rate, or extractor setting was tuned.

---

## 10. Deliverables

```
RESULTS.md            untuned baseline: tables, methods, comparison, caveats, notes
IMPROVEMENTS.md       defects, fixes, stock-vs-improved comparison
REPORT.md             this document
results/              baseline: 50 trajectories, 35 evo zips, 50 logs, 4 plots
results_improved/     fixed build: 50 trajectories, 70 evo zips, 50 logs, 8 plots
```

Representative plots:

- RGB-D baseline — `results/plots/fr3_long_office_rgbd_run4_traj_trajectories.png`
- RGB-D improved — `results_improved/plots/fr3_long_office_rgbd_run5_traj_trajectories.png`
- Monocular improved — `results_improved/plots/fr3_long_office_mono_run2_traj_trajectories.png`

The stock build cannot produce a monocular plot, because it produces no
monocular trajectory at all.

## 11. Reproducing

```bash
# build (the -j4 is required; see §4)
export MAKEFLAGS="-j4"
colcon build --symlink-install --packages-select orbslam3 --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/usr/local

# one run
ros2 launch orbslam3 tum3.launch.py mode:=rgbd \
    dataset:=<repo>/datasets/tum_rgbd/rgbd_dataset_freiburg1_desk \
    config:=<repo>/config/rgb-d/TUM1.yaml enable_viewer:=false
# SIGINT the SLAM node once playback finishes and the tracker has drained;
# the destructor writes ~/ros2_ws/KFT/KeyFrameTrajectory_*.txt

# evaluate
evo_ape tum groundtruth.txt KeyFrameTrajectory.txt -a  -v   # RGB-D  (SE(3))
evo_ape tum groundtruth.txt KeyFrameTrajectory.txt -as -v   # mono   (Sim(3))
```

Set `ORB_SLAM3_FINAL_GBA=0` to recover stock behaviour for the final BA. The
descriptor fix and the `Shutdown()` wait are correctness fixes and are not
switchable.

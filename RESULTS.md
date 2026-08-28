# ORB-SLAM3 ROS 2 integration — TUM RGB-D benchmark evaluation

Absolute trajectory error of this ORB-SLAM3 ROS 2 wrapper (`ros2_orbslam3`), evaluated against the ground truth shipped with the TUM RGB-D benchmark sequences. RGB-D and monocular only.

> **What this is.** A sanity check that the integration behaves like the system it wraps. It is not a novel benchmark contribution and not a reproduction of any published result. See *Caveats*.


## Results


### RGB-D

| Sequence | Runs | Median ATE RMSE (m) | Min (m) | Max (m) | Tracking ever lost |
|---|---|---|---|---|---|
| freiburg1_xyz | 5 | 0.0137 | 0.0130 | 0.0140 | no |
| freiburg1_desk | 5 | 0.0196 | 0.0185 | 0.0211 | no |
| freiburg2_desk | 5 | 0.0194 | 0.0183 | 0.0212 | no |
| freiburg3_long_office_household | 5 | 0.0103 | 0.0097 | 0.0116 | no |
| freiburg3_nostructure_texture_near_withloop | 5 | 0.0200 | 0.0183 | 0.0226 | no |

### Monocular

| Sequence | Runs | Median ATE RMSE (m) | Min (m) | Max (m) | Tracking ever lost |
|---|---|---|---|---|---|
| freiburg1_xyz | 0 | n/a | n/a | n/a | yes |
| freiburg1_desk | 0 | n/a | n/a | n/a | yes |
| freiburg2_desk | 0 | n/a | n/a | n/a | yes |
| freiburg3_long_office_household | 0 | n/a | n/a | n/a | yes |
| freiburg3_nostructure_texture_near_withloop | 0 | n/a | n/a | n/a | yes |

### Relative pose error (delta = 1 m)

| Sequence | Mode | Runs | Median RPE RMSE (m) | Min (m) | Max (m) |
|---|---|---|---|---|---|
| freiburg3_long_office_household | RGB-D | 5 | 0.0130 | 0.0115 | 0.0137 |
| freiburg3_nostructure_texture_near_withloop | RGB-D | 5 | 0.0198 | 0.0160 | 0.0232 |

## Methods

ORB-SLAM3 **v1.0**, vendored in-tree at `Thirdparty/ORB_SLAM3` with no upstream version file; the version was identified from the presence of the `Settings` class and `File.version: "1.0"` in the configs. Two sensor modes were evaluated, **RGB-D** and **monocular**; stereo was skipped because the TUM RGB-D sequences are not stereo and a real stereo evaluation would require EuRoC. Each sequence was run **five times per mode**, because ORB-SLAM3 is multithreaded and non-deterministic and a single run is not a result; the **median** across runs is reported, not the best. Playback used the rate the repository defaults to (`playback_rate:=0.5`, `tum3.launch.py:87-91`) and the default startup delay (`startup_delay:=8.0`), unchanged across every sequence and mode. Trajectories are the keyframe trajectories written by `SaveKeyFrameTrajectoryTUM()`. Alignment: for **RGB-D**, scale is observable from the depth channel, so trajectories were aligned with **SE(3)** Umeyama and no scale correction (`evo_ape ... -a`); for **monocular**, scale is not observable, so alignment was **Sim(3)**, solving for scale as well (`evo_ape ... -as`) — without this the monocular numbers would be arbitrary. This mirrors the ORB-SLAM3 paper's own stated protocol: *"aligning the estimated trajectory with ground-truth using a Sim(3) transformation in the pure monocular case, and a SE(3) transformation in the rest of sensor configurations."* Relative pose error used `--delta 1 --delta_unit m`. **Machine:** AMD Ryzen 7 5800H, 8 cores / 16 threads, 4.46 GHz max, **15.5 GiB RAM (16221532 kB)**, Ubuntu 24.04.4, ROS 2 Jazzy, GCC 13.3.0, OpenCV 4.6.0, Eigen 3.4.0, evo 1.37.0.


## Comparison against published values

The comparison baseline is **ORB-SLAM2** (Mur-Artal & Tardós, *IEEE T-RO* 2017; arXiv:1610.06475v2), **Table III**, captioned *"TUM RGB-D DATASET. COMPARISON OF TRANSLATION RMSE (m)"*, ORB-SLAM2 (RGB-D) column. Figures were read from the paper text, not recalled.

Their protocol matches ours: *"In order to account for the non-deterministic nature of the multi-threading system, we run each sequence 5 times and show median results for the accuracy of the estimated trajectory."* Their hardware: *"an Intel Core i7-4790 desktop computer with 16Gb RAM."*

| Sequence | This integration, median (m) | ORB-SLAM2 Table III (m) | Ratio |
|---|---|---|---|
| freiburg1_xyz | 0.0137 | not in Table III | — |
| freiburg1_desk | 0.0196 | 0.016 | 1.23x |
| freiburg2_desk | 0.0194 | 0.009 | 2.15x |
| freiburg3_long_office_household | 0.0103 | 0.010 | 1.03x |
| freiburg3_nostructure_texture_near_withloop | 0.0200 | 0.019 | 1.05x |

### Caveats

1. **This is a sanity check, not a reproduction.** The system under test is ORB-SLAM3 v1.0; the published figures are ORB-SLAM2. The ORB-SLAM3 RGB-D pipeline is descended from ORB-SLAM2 but is not the same system, and the two are not expected to produce identical numbers.

2. **Hardware differs from the reference paper.** ORB-SLAM3 processes frames in real time, so a slower or more heavily loaded machine drops frames and degrades accuracy. Any gap must be checked against this before it is attributed to the integration. The reference machine was an Intel Core i7-4790 (4C/8T, 2014) with 16 GB RAM; this machine is an AMD Ryzen 7 5800H (8C/16T, 2021) with 15.5 GiB, i.e. not slower.

3. **The ORB-SLAM3 *paper* reports no TUM RGB-D results** — its Section VII evaluates EuRoC and TUM-VI only, verified directly in the paper text (arXiv:2007.11898v2). That is a statement about *that paper only*. Third-party evaluations of ORB-SLAM3 on TUM RGB-D do exist in the literature, and no claim is made here that this is the first or only such measurement.

If the medians land in a comparable range, the integration is behaving correctly. That is the entire claim being made.


## Notes — what did not work or could not be run

1. **Monocular produced no trajectory on any sequence.** All 25 monocular runs ended with zero keyframes: the tracker initialised and immediately reset, repeatedly, until the sequence ended with an empty map. The rows are kept in the table as failures rather than dropped. The reset counts were *bit-identical* across all five runs of each sequence (46/46, 70/70, 360/360, 330/330, 33/33), so this is a deterministic defect, not run-to-run non-determinism. Root cause was subsequently identified as descriptor corruption in the repository's modified `ORBextractor.cc`; the diagnosis and fix are in `IMPROVEMENTS.md`. **The numbers in this document are the unmodified baseline and were not regenerated after the fix.**

2. **`evo_ape` and `evo_rpe` fail on every monocular run.** The trajectory files are empty, so evo reports `TUM trajectory files must have 8 entries per row`. This is a consequence of item 1, not a separate problem.

3. **No monocular trajectory-vs-ground-truth plot could be produced from this baseline**, because no monocular trajectory exists. The brief asks for one plot per mode; the RGB-D plot is in `results/plots/`. A monocular plot generated from the fixed build is provided in `IMPROVEMENTS.md` and is clearly labelled as such, so it is not mistaken for a baseline result.

4. **Relative pose error is RGB-D only.** The brief asks for RPE on the two freiburg3 sequences; monocular RPE could not be computed for the same reason.

5. **`freiburg1_xyz` has no published ORB-SLAM2 RGB-D figure.** It is absent from Table III, so no ratio is given for that row.

6. **Stereo was not run**, per the brief: the TUM RGB-D sequences are not stereo.

7. **The build needed a patch to complete.** `colcon build` OOM-killed `cc1plus` on `LocalMapping.cc` and `LoopClosing.cc`: colcon defaults to one compile job per core (16 here) and ORB-SLAM3's heavy `-O3` translation units need ~2-4 GB each on a 15.5 GiB machine. Building with `MAKEFLAGS=-j4` succeeds. No source change was required for the build itself. A Python venv placed inside the workspace also needs a `COLCON_IGNORE` marker or colcon fails during package discovery.

8. **`config/rgb-d/associations/` is not used by this ROS 2 path.** The brief notes these files exist; `scripts/tum_publisher.py` instead performs its own nearest-neighbour RGB-to-depth association with a 20 ms threshold (`tum_publisher.py:168-191`), which matches the default in TUM's own `associate.py`. Association loss is negligible (e.g. freiburg2_desk uses all 2965 frames).

9. **Trajectory filenames collide at minute granularity.** The node writes `KeyFrameTrajectory_%Y.%m.%d_%H.%M.txt`, so two runs finishing in the same minute would overwrite each other. The harness claims each file by modification time and renames it immediately after each run to avoid this.


## Per-run detail

| Sequence | Mode | Run | Keyframes | Maps created | Loss events | ATE RMSE (m) |
|---|---|---|---|---|---|---|
| fr1_xyz | RGB-D | 1 | 72 | 1 | 0 | 0.0137 |
| fr1_xyz | RGB-D | 2 | 69 | 1 | 0 | 0.0135 |
| fr1_xyz | RGB-D | 3 | 75 | 1 | 0 | 0.0140 |
| fr1_xyz | RGB-D | 4 | 69 | 1 | 0 | 0.0130 |
| fr1_xyz | RGB-D | 5 | 73 | 1 | 0 | 0.0138 |
| fr1_desk | RGB-D | 1 | 137 | 1 | 0 | 0.0211 |
| fr1_desk | RGB-D | 2 | 136 | 1 | 0 | 0.0185 |
| fr1_desk | RGB-D | 3 | 138 | 1 | 0 | 0.0196 |
| fr1_desk | RGB-D | 4 | 137 | 1 | 0 | 0.0196 |
| fr1_desk | RGB-D | 5 | 134 | 1 | 0 | 0.0203 |
| fr2_desk | RGB-D | 1 | 260 | 1 | 0 | 0.0183 |
| fr2_desk | RGB-D | 2 | 268 | 1 | 0 | 0.0202 |
| fr2_desk | RGB-D | 3 | 269 | 1 | 0 | 0.0212 |
| fr2_desk | RGB-D | 4 | 266 | 1 | 0 | 0.0188 |
| fr2_desk | RGB-D | 5 | 274 | 1 | 0 | 0.0194 |
| fr3_long_office | RGB-D | 1 | 320 | 1 | 0 | 0.0097 |
| fr3_long_office | RGB-D | 2 | 303 | 1 | 0 | 0.0116 |
| fr3_long_office | RGB-D | 3 | 292 | 1 | 0 | 0.0115 |
| fr3_long_office | RGB-D | 4 | 308 | 1 | 0 | 0.0103 |
| fr3_long_office | RGB-D | 5 | 311 | 1 | 0 | 0.0098 |
| fr3_nstr_tex_near_loop | RGB-D | 1 | 56 | 1 | 0 | 0.0200 |
| fr3_nstr_tex_near_loop | RGB-D | 2 | 44 | 1 | 0 | 0.0226 |
| fr3_nstr_tex_near_loop | RGB-D | 3 | 72 | 1 | 0 | 0.0183 |
| fr3_nstr_tex_near_loop | RGB-D | 4 | 67 | 1 | 0 | 0.0193 |
| fr3_nstr_tex_near_loop | RGB-D | 5 | 51 | 1 | 0 | 0.0213 |
| fr1_xyz | Monocular | 1 | 0 | 1 | 70 | n/a |
| fr1_xyz | Monocular | 2 | 0 | 1 | 70 | n/a |
| fr1_xyz | Monocular | 3 | 0 | 1 | 70 | n/a |
| fr1_xyz | Monocular | 4 | 0 | 1 | 70 | n/a |
| fr1_xyz | Monocular | 5 | 0 | 1 | 70 | n/a |
| fr1_desk | Monocular | 1 | 0 | 1 | 46 | n/a |
| fr1_desk | Monocular | 2 | 0 | 1 | 46 | n/a |
| fr1_desk | Monocular | 3 | 0 | 1 | 46 | n/a |
| fr1_desk | Monocular | 4 | 0 | 1 | 46 | n/a |
| fr1_desk | Monocular | 5 | 0 | 1 | 46 | n/a |
| fr2_desk | Monocular | 1 | 0 | 1 | 360 | n/a |
| fr2_desk | Monocular | 2 | 0 | 1 | 360 | n/a |
| fr2_desk | Monocular | 3 | 0 | 1 | 360 | n/a |
| fr2_desk | Monocular | 4 | 0 | 1 | 360 | n/a |
| fr2_desk | Monocular | 5 | 0 | 1 | 360 | n/a |
| fr3_long_office | Monocular | 1 | 0 | 1 | 330 | n/a |
| fr3_long_office | Monocular | 2 | 0 | 1 | 330 | n/a |
| fr3_long_office | Monocular | 3 | 0 | 1 | 330 | n/a |
| fr3_long_office | Monocular | 4 | 0 | 1 | 330 | n/a |
| fr3_long_office | Monocular | 5 | 0 | 1 | 330 | n/a |
| fr3_nstr_tex_near_loop | Monocular | 1 | 0 | 1 | 33 | n/a |
| fr3_nstr_tex_near_loop | Monocular | 2 | 0 | 1 | 33 | n/a |
| fr3_nstr_tex_near_loop | Monocular | 3 | 0 | 1 | 33 | n/a |
| fr3_nstr_tex_near_loop | Monocular | 4 | 0 | 1 | 33 | n/a |
| fr3_nstr_tex_near_loop | Monocular | 5 | 0 | 1 | 33 | n/a |

`Maps created` > 1 means the tracker lost the map and re-initialised a new one in the atlas; 1 means tracking held for the whole sequence. `Loss events` counts `Fail to track local map!` and `Wrong initialization, reseting` in the run log.

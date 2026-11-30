# RGB-D house reconstruction benchmark

[Run the meeting demo](#meeting-demo) · [Mapping and capture instructions](../README.md#handheld-rgb-d-mapping)

This benchmark compares reconstructions of the same Gazebo house. The expanded dataset combines 1,300 west-loop views with 709 targeted east-side views behind the dining chairs and around the refrigerator. Mapping inputs were synchronized 640 × 480 RGB-D frames and camera intrinsics. Simulator poses were used for scoring and for the reference reconstruction. They were also used to rigidly align the start of estimated trajectories for scoring, with metric scale fixed.

## Expanded survey

Depth results use 32 views withheld from surface fusion. Errors are absolute depth differences on valid overlapping rays. Depth coverage is the share of valid observed rays with a reconstructed surface. Within 10 cm uses all valid observed rays, including missing surfaces. Trajectory errors are measured on each method's available matched timestamps.

| Reconstruction | Median depth error | 90th-percentile depth error | Depth coverage | Within 10 cm |
|---|---:|---:|---:|---:|
| **RTAB-Map + global bundle adjustment + TSDF** | **1.6 cm** | **6.4 cm** | **99.0%** | **94.1%** |
| RTAB-Map + TSDF | 10.3 cm | 86.9 cm | 98.0% | 48.4% |
| ORB-SLAM3 + TSDF | 2.1 cm | 7.7 cm | 82.9% | 77.9% |
| Simulator poses + TSDF reference | 0.3 cm | 1.4 cm | 99.7% | 98.8% |

| Estimated trajectory | Scored poses | Median position error | 95th-percentile position error | Median rotation error |
|---|---:|---:|---:|---:|
| RTAB-Map + global bundle adjustment | 983 | 4.4 cm | 15.1 cm | 0.60° |
| RTAB-Map | 983 | 15.8 cm | 67.5 cm | 2.97° |
| ORB-SLAM3 | 1,258 | 3.5 cm | 7.3 cm | 0.34° |

ORB-SLAM3 had lower trajectory error on its scored poses. The bundle-adjusted RTAB-Map reconstruction had stronger surface coverage and depth agreement on the same views.

## Targeted recapture

The previous and expanded bundle-adjusted meshes were evaluated against the same held-out east-side views. Samples are valid depth rays ending in the target region.

| Region | Samples | Previous within 10 cm | Expanded within 10 cm |
|---|---:|---:|---:|
| Dining area around the chairs | 61,359 | 63.9% | **93.7%** |
| Refrigerator-side floor and surfaces | 58,737 | 59.1% | **79.1%** |

![Handheld RGB-D views around the chairs and refrigerator](images/targeted-capture.jpg)

## Earlier checks

- On the first handheld loop, global bundle adjustment reduced median held-out depth error from **6.3 to 1.8 cm** and the 90th percentile from **34.6 to 7.9 cm**.
- On the fixed-camera Diffbot recording, replay with tracking recovery tracked **1,695 of 1,739** frames. Bundle adjustment reduced the worst surveyed stop error from **1.24 to 1.13 m**, so the fixed-camera recording still had substantial local drift.
- In a separate revisit-pair test, SuperPoint + LightGlue passed **10 of 11** pairs versus **5 of 11** for ORB matching. A pass required at least 20 depth-verified inliers, translation error below 10 cm, and rotation error below 4°. Learned matches were evaluated separately from the expanded map.

These measurements describe simulation. The refrigerator side remains the weaker region. For physical surveys, check repeat passes and measure critical doorway widths and clearances.

## Meeting demo

From the repository root:

```bash
python3 -m http.server 8765 --bind 127.0.0.1 --directory benchmark/demo
```

Open [localhost:8765](http://127.0.0.1:8765/). Use a different port if it is already in use. Start with **Expanded · RTAB-Map + bundle adjustment + TSDF**, then switch to **Expanded · RTAB-Map + TSDF** to show the effect of bundle adjustment. The ORB-SLAM3 reconstruction and the simulator-pose reference are also included. Drag to orbit, Shift-drag to pan, scroll to zoom, and lower the height limit to inspect the floor.

![Expanded bundle-adjusted TSDF mesh in the meeting viewer](images/expanded-view.jpg)

The demo contains simplified meshes. The tables use full-resolution reconstructions. [Depth metrics](results/expanded-depth.json) · [Target coverage](results/target-coverage.json) · [Trajectory metrics](results/) · [Learned-match results](results/learned-matching.json)

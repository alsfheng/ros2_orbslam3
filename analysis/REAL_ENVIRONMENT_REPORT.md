# Geometric consistency of a real-environment RGB-D map

**Run:** `my_office_v2`, 2026-08-28 13:29, ORB-SLAM3 RGB-D, live Intel RealSense D435i capture
**Inputs:** `KeyFrameTrajectory_2026.08.28_13.29_my_office_v2.txt`,
`MapPointCloud_2026.08.28_13.29_my_office_v2.{pcd,ply}`
**Analysis date:** 2026-09-01

---

## Limitation

This run was made in a real room with **no motion-capture ground truth**. Absolute
trajectory error cannot be computed for it and is not reported anywhere in this
document. What is reported is **internal geometric consistency**: how well the map
agrees with references that are known independently of the SLAM system — surfaces
known to be planar, surfaces known to be mutually perpendicular, the direction of
gravity as recovered from the camera's own attitude, and (where the operator supplies
them) distances measured with a tape. None of the numbers below is an accuracy figure.
A consistent map can still be a wrong map: a uniform scale error, for instance, leaves
every planarity and perpendicularity statistic untouched. Section 3, the one part of
this analysis that could detect such an error, **did not run**, because no tape
measurements were supplied — see [Section 3](#3-scale-verification-not-run).

A second limitation is specific to what ORB-SLAM3 saves. The point cloud is not a
fused depth reconstruction; it is the **sparse map of triangulated ORB features**,
13 643 points for the whole room. ORB features live on corners and texture, so blank
painted walls and plain floors — exactly the large planar surfaces this kind of
analysis normally leans on — are the surfaces least likely to appear in it. That
shapes almost every result below.

---

## 1. Inventory

### 1.1 Point cloud

The `.pcd` and `.ply` files hold the **same data**: both contain 13 643 points and the
maximum absolute coordinate difference between them, point for point in file order, is
**0.0 m**.

| Property | Value |
|---|---|
| Points | 13 643 |
| Bounding box, min (m) | (−1.7336, −1.5786, −2.3244) |
| Bounding box, max (m) | (4.3701, 1.4933, 3.1786) |
| Bounding box, extent (m) | 6.104 × 3.072 × 5.503 |
| Centroid (m) | (−0.0309, 0.2761, 0.0559) |
| Colour | Present in the `.ply` only, and constant: every vertex is `255 255 255`. No usable colour information. |
| Normals | Absent from both files |

The bounding box is inflated by a handful of far outliers. The central 99 % of the
points fit inside 3.02 × 1.83 × 4.00 m — less than a fifth of the volume the full
bounding box implies. Renders below therefore use a 0.5–99.5 percentile box and state
how many points fall outside it (23 of 13 643).

### 1.2 Trajectory

| Property | Value |
|---|---|
| Keyframes | 187 |
| Duration | 237.57 s |
| Total path length | 7.918 m |
| Straight-line start to end | 0.424 m |
| Mean inter-keyframe spacing | 0.0426 m |
| Median inter-keyframe spacing | 0.0281 m |
| Max inter-keyframe spacing | 0.4863 m |
| Min inter-keyframe spacing | 0.0022 m |
| Mean inter-keyframe interval | 1.277 s |
| Max inter-keyframe interval | 13.246 s |
| Trajectory bounding box (m) | 0.933 × 0.313 × 0.754 |

**This was an in-place panoramic sweep, not a walk through the room.** The camera
never moved more than 0.71 m from where it started, while accumulating 1 472° of
rotation — roughly four full turns — over four minutes. That single fact governs the
interpretation of everything that follows: parallax is small, every surface is seen
from essentially one vantage point, and range from the camera to the mapped structure
is short — median 1.01 m, 90th percentile 1.61 m, 99th percentile 2.34 m, and 4.81 m
at the single furthest outlier.

Gravity was estimated from the keyframe orientations alone (the dominant eigenvector
of Σ dᵢdᵢᵀ over the per-keyframe world-frame camera *y* axes, which is down in the
optical convention ORB-SLAM3 uses). It is well determined: the eigenvalues are
173.1 / 9.5 / 4.4, and the resulting up axis is (−0.1885, −0.9579, +0.2165) in map
coordinates. Because it comes from camera attitude and not from the map's surfaces,
it serves as an independent reference in [Section 4](#4-structural-consistency).

### 1.3 Renders

| Figure | File |
|---|---|
| Top-down | `figures/01_cloud_topdown.png` |
| Oblique A | `figures/02_cloud_oblique_a.png` |
| Oblique B | `figures/03_cloud_oblique_b.png` |
| Trajectory over the cloud | `figures/04_trajectory_overlay.png` |
| Orthographic footprint | `figures/05_footprint.png` |
| Orthographic elevation | `figures/06_elevation.png` |

The last two are flat orthographic projections in the gravity-aligned frame. They are
easier to read than any 3D projection of a sparse cloud and are what the rest of this
report refers to.

---

## 2. Planar residual analysis

### 2.1 Why the procedure needed two guards

The brief specifies RANSAC at a 0.02 m distance threshold with 1 000 iterations,
followed by a total-least-squares refit of the inliers. Applied bare to this cloud,
`segment_plane` returns nonsense: its "largest plane" slices diagonally across three
metres of unrelated structure and collects 1 900 points. At 2 cm tolerance a diffuse
sparse point set always admits some slab holding a large fraction of it.

Such a fit is recognisable from its own residuals. If the inliers merely fill the
tolerance band uniformly, the RMS residual tends to that of a uniform distribution on
[−t, +t], namely **t/√3 = 11.55 mm** for t = 0.02 m. A genuine surface sits well below
that. Every fit in this section is reported with its **degeneracy ratio**, RMS ÷
11.55 mm; a ratio approaching 1 means the "plane" is an artefact of the threshold.

Two guards were therefore applied before the refit, and both are visible in the
results:

1. RANSAC runs **inside spatially connected components** (DBSCAN, ε = 0.15 m,
   min 15 points), so a hypothesis cannot span disconnected parts of the room.
2. Inliers whose **local surface normal** (PCA over the 30 nearest neighbours within
   0.15 m) disagrees with the hypothesis normal by more than 40° are dropped, and only
   the largest connected remainder (DBSCAN, ε = 0.25 m) is kept.

The RANSAC parameters themselves are exactly as specified. A candidate is **accepted**
as a surface if its degeneracy ratio is below 0.80 (RMS < 9.24 mm), its longer in-plane
extent is at least 0.30 m, and its shorter extent at least 0.10 m. 13 candidates were
found; **7 were accepted**.

Surfaces are named by orientation relative to the gravity axis, with a 15° tolerance:
`V` within 15° of vertical, `H` within 15° of horizontal, `O` oblique. They are
**not** named floor / ceiling / wall, because — as Section 5 shows — none of them is
one.

### 2.2 Accepted surfaces

All residual statistics are signed orthogonal distances of every retained inlier to
the **total-least-squares refit**, in millimetres.

| Surface | Class | RANSAC inliers | Retained | RMS | Mean abs | SD | p95 | Max | Degeneracy ratio | In-plane extent (m) | Median range (m) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---|---:|
| V1 | vertical | 1903 | 1647 | **3.9** | 2.5 | 3.9 | 8.5 | 25.1 | 0.34 | 0.54 × 0.36 | 0.35 |
| V2 | vertical | 508 | 171 | **4.7** | 3.1 | 4.7 | 11.5 | 16.0 | 0.41 | 0.87 × 0.12 | 1.35 |
| V3 | vertical | 436 | 175 | **5.8** | 3.9 | 5.9 | 13.1 | 22.7 | 0.51 | 1.02 × 0.29 | 1.51 |
| O1 | oblique | 500 | 171 | **7.6** | 6.2 | 7.6 | 14.9 | 22.8 | 0.65 | 0.32 × 0.16 | 0.39 |
| O2 | oblique | 460 | 152 | **7.9** | 6.5 | 7.9 | 15.0 | 21.1 | 0.68 | 0.94 × 0.39 | 0.41 |
| H1 | horizontal | 953 | 693 | **8.1** | 6.7 | 8.1 | 15.3 | 22.8 | 0.70 | 1.81 × 0.64 | 0.41 |
| V4 | vertical | 739 | 384 | **8.5** | 6.7 | 8.5 | 18.7 | 24.6 | 0.74 | 0.87 × 0.42 | 0.64 |

Histograms: `figures/07_residual_histograms.png`. Locations: `figures/09_segmented_surfaces.png`.

The histograms separate the list into two groups. V1, V2 and V3 are sharply peaked
around zero — 97 %, 93 % and 91 % of their inliers fall within half the RANSAC
tolerance. These are real planar surfaces, and the best of them, V1, is flat to
**3.9 mm RMS over 1 647 points**. H1 and V4 are visibly broader and flatter, with only
76 % and 80 % inside half the tolerance; they are near the edge of what the threshold
can distinguish from a slab and should be read as weak evidence.

### 2.3 Rejected candidates

Reported rather than dropped silently, since the pattern is informative.

| Candidate | Class | Retained | RMS (mm) | Degeneracy ratio | Extent (m) |
|---|---|---:|---:|---:|---|
| rejected-7 | oblique | 157 | 9.3 | 0.81 | 1.80 × 0.40 |
| rejected-8 | horizontal | 156 | 9.7 | 0.84 | 1.82 × 0.60 |
| rejected-9 | horizontal | 229 | 9.9 | 0.86 | 1.28 × 0.55 |
| rejected-10 | oblique | 317 | 10.4 | 0.90 | 1.60 × 0.90 |
| rejected-11 | oblique | 291 | 10.5 | 0.91 | 1.28 × 1.14 |
| rejected-12 | oblique | 252 | 11.2 | 0.97 | 1.87 × 0.36 |

Every rejected candidate is large — one to two metres across — and every one sits at
a degeneracy ratio between 0.81 and 0.97. They are the threshold artefacts described
above, and they are precisely the size a room surface would be. The absence of a
genuine metre-scale plane in this map is a real finding, taken up in Section 5.

### 2.4 RANSAC hypothesis versus the least-squares estimate

The refit is not cosmetic. Comparing each RANSAC hypothesis with the total-least-squares
plane fitted to its own inliers:

| Surface | Normal rotated by | Offset changed by |
|---|---:|---:|
| V1 | 1.02° | 3.8 mm |
| V2 | 2.05° | 59.2 mm |
| V3 | 2.87° | 86.9 mm |
| O1 | 3.74° | 2.6 mm |
| O2 | 0.88° | 6.9 mm |
| H1 | 0.16° | 0.9 mm |
| V4 | 1.10° | 1.1 mm |

Up to 2.9° of normal rotation and 87 mm of offset. Reporting RANSAC's three-point
hypothesis as the plane estimate would have corrupted the perpendicularity results in
Section 4 by more than the effects being measured.

### 2.5 Fitted plane equations

Written as *ax + by + cz + d = 0* with a unit normal, in map coordinates.

| Surface | Equation |
|---|---|
| V1 | `+0.827805x −0.346489y −0.441230z +0.683076 = 0` |
| V2 | `+0.981716x −0.185984y +0.040531z +0.807669 = 0` |
| V3 | `+0.952950x −0.209331y −0.219240z +0.631700 = 0` |
| O1 | `+0.397587x +0.825305y −0.400993z −0.256799 = 0` |
| O2 | `+0.524943x +0.829357y −0.191317z −0.000962 = 0` |
| H1 | `+0.216845x +0.972165y −0.088733z −0.356580 = 0` |
| V4 | `+0.964636x −0.138514y +0.224257z +1.154642 = 0` |

### 2.6 Residual against range

For each inlier, the distance to the nearest keyframe pose was computed and residuals
were binned by that range: `figures/08_residual_vs_range.png`.

| Statistic | Value |
|---|---|
| Range covered, all inliers | 0.16 – 1.71 m |
| Pooled slope, \|residual\| against range | +0.016 mm/m |
| Pooled Pearson r | +0.001 |
| Within-surface slope (each surface's own mean removed) | −0.354 mm/m |
| Within-surface Pearson r | −0.030 |

**No range dependence is detectable.** The brief notes that structured-light depth
noise grows with range and that the absence of a trend is itself worth noting, so:

Per surface, the slopes do not even agree in sign — V1 +17.7, V2 −17.3, V3 −17.3,
O1 −15.5, O2 +17.6, H1 −5.6, V4 +6.2 mm/m. Three factors explain this, and none of
them is evidence that the depth sensor is range-independent.

1. **The lever arm is too short.** Each surface spans only 0.15–0.70 m of range, and
   the whole dataset only reaches 1.7 m. The D435i's depth error grows roughly with
   the square of range and is well under a centimetre inside 2 m; there is no room
   here for the effect to emerge above the ~4–9 mm residuals being measured.
2. **The pooled curve is confounded.** Because each surface occupies its own narrow
   range band, a pooled curve mostly encodes *which surface* a point belongs to. It is
   plotted for completeness and marked as confounded; the within-surface slope is the
   statistic to read.
3. **These are not raw depth samples.** ORB-SLAM3 map points are bundle-adjusted
   triangulations. Optimisation redistributes depth error into pose error and into the
   map as a whole, which attenuates the per-point range signature that a raw depth
   image would show.

Testing for range dependence properly would need a run that observes one large surface
from 1 m out to 4 m or more. This run cannot do it.

---

## 3. Scale verification — NOT RUN

**Status: not run.** This section requires `analysis/room_measurements.csv`, containing
tape-measured distances for five or six features identifiable in the cloud. That file
was not supplied and its contents cannot be substituted for or inferred from the map —
the whole point of the section is to compare the map against an external ruler.

It is worth being explicit about what is lost. Sections 2, 4 and 5 are all invariant to
a uniform scale error: multiply the entire map by 1.05 and every planar residual, every
inter-plane angle, and every consistency statistic in this report changes by at most
5 % of a millimetre-scale quantity, while the room is reported 5 % too large. Section 3
is the only check here that can catch a wrong `RGBD.DepthMapFactor` or wrong focal
length. Its absence is the largest single gap in this analysis.

To close it, `analysis/room_measurements.template.csv` has been generated with every
map-measurable feature already computed. Fill in `label` and `measured_m` for five or
six rows and save the result as `analysis/room_measurements.csv`, then rerun
`scripts/03_scale.py`. The template's preview column holds the map value for each
feature so the tape targets can be chosen sensibly:

| Recipe | Map value (m) | What it is |
|---|---:|---|
| `extent:H1` | 1.806 | longer side of the large horizontal surface |
| `extent2:H1` | 0.644 | shorter side of the same surface |
| `extent:V3` | 1.018 | longer side of vertical surface V3 |
| `extent:V4` | 0.874 | longer side of vertical surface V4 |
| `extent:V1` | 0.537 | longer side of the best-fit vertical patch |
| `extent2:V1` | 0.365 | shorter side of the same patch |
| `plane_pair:V2:V4` | 0.239 | separation of the only near-parallel pair (misaligned 10.9°) |
| `span:up` | 1.920 | vertical span of the mapped points |
| `span:h1` | 3.114 | horizontal span, axis 1 |
| `span:h2` | 4.197 | horizontal span, axis 2 |

The brief asks for plane-to-plane distances in preference to point picks, because a
plane fit averages over thousands of points. **This map offers almost none.** Only one
pair of accepted surfaces is even approximately parallel (V2 and V4, misaligned by
10.9°, separated by 0.239 m), and a 10.9° misalignment makes their separation a poor
substitute for a parallel-wall distance. There is no floor–ceiling pair and no
opposite-wall pair, for the reasons in Section 5. Everything else the template offers
is a patch extent, which is a **lower bound** on the physical object — the segmented
inliers reach the true edge only where features were tracked all the way to it.

The script also accepts explicit point pairs (`points:x1,y1,z1|x2,y2,z2`) and reports
a picking uncertainty for them, taken from the mean distance to the eight nearest map
points at each end. Where a row is measured that way, the report it produces will say
so and quote that uncertainty, per the brief.

When the CSV exists, `03_scale.py` produces the required table (label, tape-measured,
map-measured, absolute error, percent error), the mean absolute percent error, and the
mean **signed** percent error. The signed mean is the diagnostic that matters: a
consistent same-sign offset across features points to a depth-factor or intrinsics
problem, whereas a near-zero mean with a wide spread points to drift or picking noise.

---

## 4. Structural consistency

### 4.1 Against gravity

Gravity here is estimated from the keyframe orientations (Section 1.2), not from the
map surfaces, so this is a genuine comparison against an independent reference.

| Surface | Class | Inliers | Normal's tilt from the gravity axis | Deviation from ideal |
|---|---|---:|---:|---:|
| V4 | vertical | 384 | 90.0° | **0.0°** from vertical |
| V2 | vertical | 171 | 89.9° | **0.1°** from vertical |
| V3 | vertical | 175 | 88.5° | **1.5°** from vertical |
| V1 | vertical | 1647 | 85.4° | **4.6°** from vertical |
| H1 | horizontal | 693 | 7.6° | **7.6°** from horizontal |
| O1 | oblique | 171 | 17.8° | — (not a room surface) |
| O2 | oblique | 152 | 20.8° | — (not a room surface) |

Three of the four vertical surfaces stand within 1.5° of the gravity axis recovered
from the camera's own attitude, and one of them within 0.1°. Two estimates that share
no input — surface geometry on one side, camera attitude integrated over 187 keyframes
and four full rotations on the other — agree to about a degree. That is the strongest
consistency result in this report.

V1 is the outlier at 4.6°, despite being by far the best-fitting plane (3.9 mm RMS over
1 647 points). A surface can be extremely flat and still not be plumb: the most likely
reading is that V1 is a genuinely tilted object face, a screen or a propped board,
rather than a map error. Nothing here can separate those two explanations.

### 4.2 Pairwise angles

All 21 pairs of accepted surfaces. Deviation from 90° is the quantity the brief asks
for; deviation from 0° is included because most pairs here are closer to parallel than
to perpendicular.

| Pair | Angle | Dev. from 90° | Dev. from 0° | Types |
|---|---:|---:|---:|---|
| V3–H1 | 88.7° | **1.3°** | 88.7° | vertical / horizontal |
| V2–H1 | 88.4° | **1.6°** | 88.4° | vertical / horizontal |
| H1–V4 | 86.9° | **3.1°** | 86.9° | horizontal / vertical |
| V1–H1 | 83.2° | **6.8°** | 83.2° | vertical / horizontal |
| O1–V4 | 79.7° | 10.3° | 79.7° | oblique / vertical |
| V1–O1 | 77.3° | 12.7° | 77.3° | vertical / oblique |
| V2–O1 | 77.3° | 12.7° | 77.3° | vertical / oblique |
| V1–O2 | 76.6° | 13.4° | 76.6° | vertical / oblique |
| V3–O1 | 72.9° | 17.1° | 72.9° | vertical / oblique |
| O2–V4 | 69.6° | 20.4° | 69.6° | oblique / vertical |
| V2–O2 | 69.3° | 20.7° | 69.3° | vertical / oblique |
| V3–O2 | 68.4° | 21.6° | 68.4° | vertical / oblique |
| V1–V4 | 41.6° | 48.4° | 41.6° | vertical / vertical |
| V1–V2 | 30.8° | 59.2° | 30.8° | vertical / vertical |
| V3–V4 | 26.0° | 64.0° | 26.0° | vertical / vertical |
| O1–H1 | 22.5° | 67.5° | 22.5° | oblique / horizontal |
| O2–H1 | 20.4° | 69.6° | 20.4° | oblique / horizontal |
| V1–V3 | 16.6° | 73.4° | 16.6° | vertical / vertical |
| V2–V3 | 15.1° | 74.9° | 15.1° | vertical / vertical |
| O1–O2 | 14.1° | 75.9° | 14.1° | oblique / oblique |
| V2–V4 | 10.9° | 79.1° | 10.9° | vertical / vertical |

Four pairs fall within 10° of perpendicular, mean deviation 3.2°, worst 6.8°. **All
four are a vertical surface against H1**, the one accepted horizontal surface. No pair
of *vertical* surfaces is anywhere near perpendicular — the closest is V1–V4 at 41.6°,
which is 48.4° away from square.

That is not a measurement of a crooked room. It means these vertical patches are not
the room's walls. They are faces of objects standing at whatever angles the furniture
happens to sit at, and a perpendicularity test between two arbitrary object faces
measures nothing. The only meaningful perpendicularity statements available from this
map are the four vertical-to-horizontal pairs, and those are consistent to 1.3–6.8°.

**As the brief requires:** a real room is not perfectly square, and neither is real
furniture. Each deviation above bounds the *sum* of map error and actual construction
or placement error. It does not isolate map error, and nothing in this dataset can.

### 4.3 Trajectory closure

| Quantity | Value |
|---|---|
| Start-to-end position gap | **0.424 m** |
| Total path length | 7.918 m |
| Maximum excursion from the start | 0.708 m |
| Gap as a fraction of maximum excursion | 0.60 |

The camera did return to the neighbourhood of its starting position, but the gap is
large relative to the excursion — 42 cm of gap against 71 cm of maximum excursion.

Two readings are possible and this data cannot separate them. Either the operator
physically set the camera down 42 cm from where they picked it up, which is entirely
ordinary for a handheld sweep and would make the gap meaningless as a drift measure;
or the map drifted. There is no external position reference to say which. The gap is
therefore reported as a number, not as a drift figure.

**On loop closure:** no ORB-SLAM3 console log was retained for this run (`~/ros2_ws/log`
holds only colcon build logs), so whether a loop closure fired cannot be established,
and the gap cannot be labelled pre- or post-closure. What can be said is that the
figure above is measured on the `KeyFrameTrajectory` file, which ORB-SLAM3 writes after
its final optimisation — so it is post-whatever-optimisation-occurred, including the
final global bundle adjustment this fork performs on shutdown (commit `be1befe`). To
resolve this on a future run, capture the node's stdout; loop-closure events are logged
there.

See `figures/10_excursion.png`.

---

## 5. Failures and limitations

### 5.1 No floor was captured

| Quantity | Value |
|---|---|
| Lowest map point, below the mean camera height | 1.177 m |
| Points more than 1 m below the camera | 169 (1.2 % of the cloud) |
| 1st percentile of point elevation from the camera | −41.4° |
| Horizontal surfaces segmented below camera height − 0.8 m | **none** |

The only accepted horizontal surface, H1, sits 0.33 m below the camera. A floor would
be roughly 1.1–1.5 m below a handheld camera. Nothing was segmented there, and the
cloud barely reaches that far down. **The floor was never observed** — the camera was
swept horizontally and never pointed down.

### 5.2 No ceiling was captured

| Quantity | Value |
|---|---|
| Highest map point, above the mean camera height | 1.306 m |
| Points more than 1 m above the camera | 36 (0.3 % of the cloud) |
| 99th percentile of point elevation from the camera | +21.3° |
| Points above +30° elevation | 0.03 % |

Same cause, opposite direction. Only 36 points in the entire map are more than a metre
above the camera. **The ceiling was never observed.**

Together, 5.1 and 5.2 mean the brief's Section 2 could not be completed as written:
floor and ceiling residual analysis is not merely unreported, the data to do it does
not exist in this run. `figures/11_coverage.png`.

### 5.3 No wall was captured as a plane either

This is the substantive finding. The map contains four large connected structures, each
one to three metres long and standing where walls would stand. None of them is flat.
Forcing the best possible vertical plane through each:

| Structure | Points | Horizontal length | RMS to best vertical plane | p95 |
|---|---:|---:|---:|---:|
| 0 | 5664 | 2.58 m | **161 mm** | 315 mm |
| 1 | 3273 | 2.79 m | **206 mm** | 367 mm |
| 2 | 2183 | 2.00 m | **270 mm** | 529 mm |
| 3 | 851 | 2.17 m | **190 mm** | 340 mm |
| 4 | 749 | 0.33 m | 38 mm | 75 mm |

These are 160–270 mm thick against a 20 mm RANSAC tolerance — an order of magnitude
too deep to be walls. See `figures/12_structures_not_walls.png`, whose right-hand panel
shows the depth spread of each structure against the tolerance band.

The explanation is the one flagged in the Limitation section. ORB features attach to
texture. A blank painted wall generates almost none; the bookshelves, monitors,
cabinets and clutter standing *in front of* the wall generate a great many. What the
map records along each wall line is therefore the furniture, spread over its real
20–50 cm of depth, and the wall itself is essentially invisible. This is a property of
sparse feature maps, not a defect in this particular run, and it means **a sparse
ORB-SLAM3 map is a poor substrate for planar-residual analysis of room surfaces**. The
right input for that analysis is a fused depth reconstruction (TSDF or accumulated
registered depth frames), which this pipeline does not currently save.

### 5.4 Coverage gaps

- **Azimuth:** the sweep covers a full 360°, but a **60°-wide sector from 250° to 310°**
  holds fewer than a fifth of the mean bin count. Something there was unobserved or
  featureless.
- **Elevation:** effectively confined to −41° to +21°, as covered above.
- **Range:** 0.16–1.71 m for segmented inliers. Nothing beyond about 3 m is mapped at
  all, so the D435i's mid- and long-range behaviour is untested by this run.

### 5.5 No duplicated or doubled surfaces found

Every pair of accepted surfaces was tested for the doubling signature of a tracking or
closure failure: near-parallel (within 8°), separated by 3–40 cm, with at least 30 % of
their in-plane footprints overlapping. **No pair matched.** Consistent with this, the
keyframe trajectory contains no teleports: the largest inter-keyframe step is 0.486 m,
the highest implied speed is 0.333 m/s, and every large step is spread over seconds of
elapsed time rather than being instantaneous.

The absence of a positive finding is weak evidence here rather than strong. With only
seven accepted surfaces, most of them sub-metre patches, there is not much surface area
in which a duplicate could show up. No artefact render is included because none was
found; `figures/12_structures_not_walls.png` is the render of the one structural
anomaly this analysis did identify.

### 5.6 Keyframe insertion gaps

Fourteen intervals exceed 3 s without a new keyframe, the longest 13.2 s. They are
front-loaded: five fall in the first 40 s, all fourteen fall in the first 135 s, and
the last 100 s of the run contains none. Two consecutive gaps of 11.8 s and 11.4 s sit
at t ≈ 112–135 s. Either the camera was held still — no new keyframe is needed then —
or tracking was thin. Without the run log the two cannot be separated, though the
front-loading is at least consistent with the map filling out as the sweep progressed.

### 5.7 What could not be completed

| Item from the brief | Status |
|---|---|
| Floor plane residuals | **Not possible.** Floor never observed (5.1). |
| Ceiling plane residuals | **Not possible.** Ceiling never observed (5.2). |
| At least two wall planes | **Not possible.** No wall exists in the map as a plane (5.3). Seven other planar surfaces were analysed instead, all sub-2 m object faces. |
| Section 3, scale verification | **Not run.** No `room_measurements.csv` supplied. |
| Plane-to-plane distances preferred over point picks | **Largely unavailable.** One near-parallel pair, misaligned 10.9° (3). |
| Wall-to-wall and floor-to-ceiling separations | **Not available.** No such pairs exist in the map. |
| Wall-to-floor angles | **Not available.** Vertical-to-horizontal angles reported instead (4.2). |
| Loop closure, pre- or post- | **Unknown.** No run log retained (4.3). |
| Render of any artefact found | Structural anomaly rendered (5.3). No duplication artefact found to render (5.5). |
| Room dimensions and lighting in the methods section | **Operator input still required** (see Methods). |

---

## Methods

**Sensor and mode.** Intel RealSense D435i, RGB-D mode, live capture (confirmed by the
operator). Configuration `config/rgb-d/RealSense_D435i.yaml`: pinhole model,
fx 617.201, fy 617.362, cx 324.637, cy 242.462, zero distortion coefficients,
640 × 480 at 30 fps, `RGBD.DepthMapFactor` 1000.0, `Stereo.b` 0.0745 m,
`Stereo.ThDepth` 40.0 (so the close/far threshold is 2.98 m), 1250 ORB features per
image over 8 pyramid levels at scale factor 1.2, FAST thresholds 20 / 7.

**SLAM system.** ORB-SLAM3 v1.0, vendored in-tree in this repository
(`ORB_SLAM3_ROS2`, package version 1.0.0), running under ROS 2 Jazzy. The fork
includes a final global bundle adjustment on shutdown and waits for the mapping threads
before saving (commit `be1befe`), so the saved trajectory and map are post-optimisation.

**Session.** 2026-08-28, 13:29 local. 237.6 s, 187 keyframes, 13 643 map points. The
camera stayed within 0.71 m of its start while rotating 1 472° — an in-place panoramic
sweep, not a traverse.

**Machine.** AMD Ryzen 7 5800H, 8 cores / 16 threads; 15 GiB RAM; NVIDIA GeForce
RTX 3060 Mobile; Ubuntu 24.04.4 LTS, kernel 6.8.0-138-generic; ROS 2 Jazzy;
OpenCV 4.6.0.

**Room and lighting.** *Not recorded, and not recoverable from the saved artefacts.*
The mapped extent spans roughly 3.1 m × 4.2 m horizontally and 1.9 m vertically, but
that is the extent of the *map points*, bounded by where features were tracked, and it
is a lower bound on the room. The operator should supply the room's actual dimensions
and approximate lighting conditions before this report is circulated.

**Analysis environment.** Python 3.12.3, Open3D **0.19.0**, NumPy 2.5.2,
SciPy 1.18.1, Matplotlib 3.11.1, in a dedicated virtual environment (Open3D is not
installed system-wide). `OMP_NUM_THREADS` is pinned to 1 before Open3D is imported:
Open3D's RANSAC draws its random samples from OpenMP worker threads, so with the
default thread count the segmentation is *not* reproducible even with a fixed seed.
Pinned, every rerun reproduces exactly. The seed is 0.

**Plane fitting.** RANSAC via `open3d.geometry.PointCloud.segment_plane` with distance
threshold **0.02 m**, `ransac_n` **3**, **1000** iterations. Hypotheses are generated
inside DBSCAN-connected components (ε 0.15 m, min 15 points, components under 200
points not searched, at most 6 planes per component); inliers are filtered by local
normal agreement within 40° (normals from PCA over the 30 nearest neighbours within
0.15 m) and reduced to their largest connected part (DBSCAN, ε 0.25 m); a minimum of
150 retained inliers is required.

**Plane estimates are total-least-squares refits of the RANSAC inliers**, never the
RANSAC hypothesis. The refit is the SVD of the mean-centred retained inliers; the
normal is the smallest-singular-value right singular vector, which minimises the sum
of squared orthogonal distances. Section 2.4 quantifies how much this changes the
answer. All reported residuals are signed orthogonal distances to that refit.

**Acceptance criterion.** Degeneracy ratio below 0.80, where the ratio is RMS ÷
(t/√3) = RMS ÷ 11.55 mm, plus a longer in-plane extent of at least 0.30 m and a shorter
extent of at least 0.10 m. The rationale is in Section 2.1.

**Gravity.** Estimated as the dominant eigenvector of Σ dᵢdᵢᵀ over the per-keyframe
world-frame camera *y* axes, sign-aligned to their mean. Independent of the map
surfaces, which is what makes Section 4.1 a real check.

**Range.** Distance from each inlier to the nearest keyframe position, via a k-d tree
over the 187 poses.

**No external ground truth exists for this run.** There is no motion capture, no
surveyed control, and no reference reconstruction. This analysis measures internal
geometric consistency against independently known references — planarity,
perpendicularity, and the gravity direction recovered from camera attitude — and,
where the operator supplies them, tape-measured distances. It does not measure
accuracy, and no number in it should be quoted as an accuracy figure.

---

## Files

```
analysis/
  REAL_ENVIRONMENT_REPORT.md          this document
  room_measurements.template.csv      pre-filled; add tape numbers, save as
                                      room_measurements.csv to enable Section 3
  run_all.sh                          reruns the whole analysis
  scripts/
    common.py                         loaders, TLS plane fit, gravity, thread pinning
    planes.py                         guarded RANSAC + TLS plane extraction
    01_inventory.py                   Section 1
    02_planes.py                      Section 2
    03_scale.py                       Section 3
    04_structure.py                   Section 4
    05_failures.py                    Section 5
  data/                               JSON results and the inlier index sets
  figures/                            all renders and plots
```

Rerun with `analysis/run_all.sh`. It expects a Python environment with
`open3d numpy scipy matplotlib`; the script prints the one-line command to build one if
`python3 -c "import open3d"` fails.

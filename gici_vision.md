# GICI Vision Pipeline: Feature Handler Notes

## Pipeline Overview

```
cell_size / max_features_per_frame
    ↓ feature_handler.cpp:249  detectFeatures()
    → controls how many 2D observations exist per frame

kfselect_* / kfselect_min_dt
    ↓ feature_handler.cpp:180  needKeyFrame()
    → controls WHICH frames become keyframes (only keyframes add states to the graph)

max_n_kfs
    ↓ feature_handler.cpp:488  setKeyFrame()
    → controls sliding window size (how many pose nodes exist in the graph at once)

landmark triangulation
    ↓ feature_handler.cpp:500  initializeLandmarks()
    → triangulated 3D points become landmark parameter blocks in the graph

reprojection error weight
    ↓ visual_estimator_base.cpp:141  addReprojectionErrorResidualBlock()
    → information matrix uses stable_feature_error_std vs feature_error_std
      based on min_observation_stable
```

---

## What is a Keyframe

A keyframe is a selected subset of frames kept in the optimization window. Not every
camera frame becomes a keyframe — most are processed for tracking then discarded.

Only keyframes do three things that matter for position:
1. Add a new pose state to the optimization graph (a new unknown to solve for)
2. Triangulate new landmarks from observations across two keyframes
3. Contribute reprojection error residuals that constrain the pose

Non-keyframe frames are used only to keep feature tracks alive between keyframes.

---

## Keyframe Selection Logic (`needKeyFrame`, feature_handler.cpp:180)

The logic is an OR chain — any one condition returning true selects a new keyframe:

```
1. tracked features < kfselect_min_numkfs?        → KF  (always active)
         ↓ no
2a. (pre-init)  disparity > kfselect_min_disparity?           → KF
  OR
2b. (post-init) distance > kfselect_min_dist_metric
                OR angle > kfselect_min_angle?                → KF
         ↓ no
3. time since last KF > kfselect_min_dt?           → KF  (time fallback)
         ↓ no
   not a keyframe
```

The time check is a guaranteed floor — a new keyframe will always be created at least
every `kfselect_min_dt` seconds regardless of motion.

---

## Role of `global_scale_initialized_`

Controls which motion metric is used for keyframe selection (step 2 above).

**Before** (`global_scale_initialized_ == false`) — uses pixel disparity:
- New keyframe if pixel motion between current frame and last keyframe > `kfselect_min_disparity`
- 2D image-space metric, works before metric scale is known

**After** (`global_scale_initialized_ == true`) — uses metric distance + angle:
- New keyframe if translation > `kfselect_min_dist_metric` OR rotation > `kfselect_min_angle`
- 3D metric-space, meaningful only once scale is known

Set to true at `gnss_imu_camera_srr_estimator.cpp:234`, inside `visualInitialization()`,
at the same moment `visual_initialized_` becomes true. Before visual initialization
completes, `global_scale_initialized_` is always false.

---

## Why Baseline Matters for Position Accuracy

Landmarks are triangulated from two keyframe observations. Accuracy depends on the
baseline (distance between the two keyframes):

```
Small baseline:              Large baseline:
  KF1  KF2                    KF1            KF2
   \   /                        \              /
    \ /  ← shallow angle         \            /
     X     → depth ambiguous      \          /
                                   X  ← well-constrained depth
```

A reprojection error residual connects: current pose, landmark position, camera
extrinsics. If the landmark's 3D position is uncertain (poorly triangulated), the
optimizer adjusts the pose to explain the error instead — pulling the position estimate
in the wrong direction.

**One sentence:** Bad baseline → bad landmark depth → optimizer trades pose accuracy
to satisfy bad reprojection constraints → position degrades.

---

## Baseline Checks in `initializeLandmarks` (feature_handler.cpp:500)

The program never computes "baseline" as a single number. Instead it checks the same
idea three ways — a landmark must pass **all three** to be triangulated:

| Check | Line | Parameter | What it measures |
|---|---|---|---|
| Pixel disparity | 533–535 | `min_disparity_init_landmark: 5.0` | Feature shift in image space |
| Translation norm | 539–540 | `min_translation_init_landmark: 0.1` | Metric distance between keyframe positions (m) |
| Parallax angle | 542–547 | `min_parallax_angle_init_landmark: 1.0°` | Angle between bearing vectors to the landmark |

During a vehicle stop all three fail → zero landmarks produced → `visual_initialized_`
never becomes true.

---

## Problem: Stop-Induced Zero-Baseline Keyframes

**Dataset context:** vehicle speed 0–2 m/s, stops of up to ~1 minute during data
collection. Camera at 15fps, `kfselect_min_dt: 1.0s`.

During a stop, the time fallback fires every second:
```
t=0s  KF  ← zero motion
t=1s  KF  ← zero baseline from previous
t=2s  KF  ← zero baseline
...
t=30s KF  ← window (max_n_kfs=30) now full of zero-baseline pairs
```

When visual initialization is attempted, `init_keyframes_` holds the last 2 keyframes —
both from the stop — and triangulation fails because all three baseline checks reject
every feature. `visual_initialized_` never becomes true.

---

## Fix: Minimum Disparity Guard on Time Fallback

**Files changed:**
- `include/gici/vision/feature_handler.h` — added `kfselect_min_disparity_time_based`
- `src/vision/feature_handler.cpp:225-236` — added disparity check inside time fallback
- `src/utility/option.cpp:611` — added `LOAD_COMMON(kfselect_min_disparity_time_based)`

**New logic in `needKeyFrame`:**
```cpp
if (time_duration > options_.kfselect_min_dt) {
  double disparity = getDisparity(keyframe, frame);
  if (disparity > options_.kfselect_min_disparity_time_based) {
    return true;
  }
}
```

**Default value:** `3.0` px (defined in struct).

**To use in yaml:**
```yaml
kfselect_min_disparity_time_based: 3.0
```

**To disable** (restore original time-only behavior):
```yaml
kfselect_min_disparity_time_based: -1.0
```
Setting to `-1.0` always satisfies `disparity > threshold`, so the time fallback fires
unconditionally as before. Do not use `0.0` — feature tracking noise produces tiny
non-zero disparity even when stopped, so it would not fully restore original behavior.

---

## Suggested Breakpoints for Debugging Camera Convergence

| Issue | File | Function | Line | What to inspect |
|---|---|---|---|---|
| Keyframe selection behavior | `feature_handler.cpp` | `needKeyFrame()` | 180 | `n_tracked_fts`, disparity value, which criterion fires |
| Feature count per frame | `feature_handler.cpp` | `detectFeatures()` | 249 | Is `max_n_features` > 0? |
| Triangulation failures | `feature_handler.cpp` | `initializeLandmarks()` | 533–547 | Disparity, translation, parallax values vs thresholds |
| Residuals entering graph | `visual_estimator_base.cpp` | `addReprojectionErrorResidualBlock()` | 141 | Information matrix values, landmark count |
| Visual init failure point | `gnss_imu_camera_srr_estimator.cpp` | `visualInitialization()` | 230 | Does `CHECK(found)` crash? |

---

<!-- Added 2026-04-28 -->

## Per-Frame Call Chain (detailed)

```
addImageBundle(imgs, timestamp)
  └── creates Frame objects, assigns T_cam_imu from camera config
  └── stores as curFrames()

processImageBundle()
  └── processFrameBundle()
        ├── processFrame()          (mono: cams_->numCameras() == 1)
        │     ├── trackFeatures()         LK optical flow, frame-to-frame
        │     ├── detectFeatures()        Shi-Tomasi/FAST corners fill up to max_features_per_frame
        │     └── needKeyFrame()?
        │           └── Yes → setKeyFrame()   adds to map_, enforces max_n_kfs window
        │
        └── processFrameStereo()    (stereo: cams_->numCameras() > 1)
              ├── trackFeatures()         same as mono (left camera only)
              ├── detectFeatures()        left camera only
              └── needKeyFrame()?
                    └── Yes → setKeyFrame()
                              stereoTriangulator_->compute(left, right)
                              ← immediately triangulates from left-right baseline
  └── shifts frame_bundles_ deque, drops frames older than oldest keyframe
```

For mono, landmarks can only be triangulated once the camera has **moved** (two
keyframes at different positions). For stereo, landmarks are available immediately
from the first keyframe because the inter-camera baseline is fixed and known.

---

## Landmark Life Cycle

Each detected corner starts with no 3D position. It gains one only after triangulation.
The state is stored per-feature in `frame->type_vec_[i]`:

```
kCorner
  ↓  trackFeatures() + addObservation()
     feature linked to same landmark across frames, still no 3D position
  ↓  initializeLandmarks() — passes disparity + translation + parallax checks
kSeed
     landmark->pos_ is filled, feature is used in reprojection errors
     (optimizePose uses these, and they enter the backend graph)
  ↓  addImageMeasurementAndState() adds the keyframe to the SRR graph
in_ba_graph_ = true
     landmark is now a full parameter block refined by GNSS/IMU/camera optimizer
```

Landmarks marked `kOutlier` by the bundle adjuster are skipped in future rounds.
Features that never accumulate enough observations are never triangulated and never
contribute to position.

---

## How Vision Connects to the SRR Estimator

The bridge is `visualInitialization()` in `gnss_imu_camera_srr_estimator.cpp:190–243`.
It is called every frame, but does nothing until conditions are met:

```
Every frame:
  1. Store current GNSS/IMU pose + speed_and_bias in init_solution_store_
  2. If this frame is a keyframe, push to init_keyframes_ (keep last 2 only)
  3. If init_keyframes_.size() < 2  → return false (not ready)
  4. Compute std_yaw from GNSS/IMU covariance
     If std_yaw > min_yaw_std_init_visual * D2R  → return false (not converged)
  5. For each of the 2 keyframes, find the closest GNSS/IMU pose in
     init_solution_store_ and integrate IMU to keyframe timestamp
     → assigns metric-scale absolute poses to the keyframes
     → CHECK(found) crashes here if IMU data ran out before GNSS
  6. feature_handler_->initializeLandmarks(last keyframe)
     → triangulates features using GNSS-anchored poses; gives absolute scale
  7. feature_handler_->setGlobalScaleInitialized()
     → switches needKeyFrame() from pixel-disparity to metric distance/angle
  8. addImageMeasurementAndState() × 2
     → both keyframes enter the sliding window with reprojection error residuals
  9. visual_initialized_ = true
     → from here on, every new keyframe is added directly without going through
       visualInitialization()
```

**Key implication:** step 5 requires GNSS/IMU solutions to exist at (or near) each
keyframe timestamp. If the `str_imu not registered` issue causes IMU gaps, the
interpolation at step 5 can fail to find a solution → `CHECK(found)` crashes.

---

## Key Parameters Reference (campus SRR configs)

| Parameter | File | Value | Role |
|---|---|---|---|
| `min_yaw_std_init_visual` | `post_RTK_SRR.yaml:136` | `5.0°` | GNSS/IMU convergence gate before camera activates |
| `kfselect_min_dt` | `post_RTK_SRR.yaml:182` | `1.0 s` | Time fallback for keyframe selection |
| `kfselect_min_disparity` | `post_RTK_SRR.yaml:179` | `5.0 px` | Disparity gate (pre-global-scale) |
| `kfselect_min_disparity_time_based` | default in header | `3.0 px` | Disparity gate on time-fallback (new fix) |
| `kfselect_min_numkfs` | `post_RTK_SRR.yaml:178` | `30` | Min tracked features before forcing a keyframe |
| `min_observation_stable` | SRR estimator config | `20` | Observations before landmark is trusted as stable |
| `max_n_kfs` | feature handler config | `10` | Sliding window depth (number of keyframe poses) |

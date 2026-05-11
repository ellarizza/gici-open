# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Build

```bash
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j8
```

Docker alternative:
```bash
docker build -t gici .
docker run --rm -v $(pwd):/workspace gici ./build/gici_main <config-yaml>
```

Run the main binary:
```bash
./build/gici_main <config-yaml>
# e.g.: ./build/gici_main ./option/campus/post_TC.yaml
```

There are no automated tests. Validation is done by running the estimator on a dataset and inspecting the output NMEA/trajectory file in `output/`.

## Architecture Overview

GICI is a **configuration-driven multi-sensor fusion system** (GNSS + IMU + Camera). The entire pipeline — data sources, parsers, estimators, and outputs — is defined in a single YAML config file. No code changes are needed to change the sensor fusion mode; only the YAML changes.

### Pipeline: Streamers → Formators → Estimators → Outputs

1. **Streamers** (`src/stream/`) read raw bytes from files, sockets, or ROS topics
2. **Formators** convert raw bytes to typed sensor measurements (`GnssMeasurement`, `ImuMeasurement`, images, `GnssSolution`)
3. **DataIntegration** routes measurements to the correct estimator input slot by `role` (rover/reference/ephemeris/major)
4. **MultiSensorEstimating** (`src/estimate/`) wraps each estimator with 3 threads: image frontend, measurement addin queue, and optimizer backend
5. **Estimators** (in `src/fusion/`) maintain a Ceres sliding-window graph and call `estimate()` on each new keyframe/GNSS epoch
6. **Output Formators** serialize the `Solution` struct to NMEA or TUM files

All wiring is done by `NodeHandle` / `NodeOptionHandle` (`src/utility/option.cpp`) at startup by matching `input_tags` / `output_tags` in the YAML.

### Estimator Class Hierarchy

Concrete estimators use **virtual multiple inheritance** to compose sensor bases into a single shared optimization graph:

```
EstimatorBase (one Ceres graph, one optimize() loop)
├── GnssEstimatorBase      – raw GNSS pseudorange/phase residuals (tight-coupling)
├── GnssLooseEstimatorBase – uses GNSS position solution as constraint (loose-coupling)
├── ImuEstimatorBase       – IMU pre-integration factors, speed/bias states
└── VisualEstimatorBase    – keyframe poses, landmark parameter blocks, reprojection errors
```

Raw GNSS algorithms (SPP, RTK, PPP, DGNSS) are implemented in `src/gnss/` and feed into the tight-coupling estimators via `GnssEstimatorBase`. The bundled `third_party/rtklib` provides GNSS positioning primitives; `third_party/rpg_svo` and `third_party/rpg_vikit` provide visual odometry and camera utilities; `third_party/fast` provides the FAST feature detector.

Concrete classes (all in `src/fusion/`):

| Class | Sensors | Coupling |
|---|---|---|
| `SppImuTcEstimator` | SPP + IMU | Tight |
| `RtkImuTcEstimator` | RTK + IMU | Tight |
| `PppImuTcEstimator` | PPP + IMU | Tight |
| `GnssImuLcEstimator` | GNSS solution + IMU | Loose |
| `GnssImuCameraSrrEstimator` | GNSS solution + IMU + Camera | Semi-tight (SRR) |
| `SppImuCameraRrrEstimator` | SPP raw + IMU + Camera | Raw-raw-raw (RRR) |
| `RtkImuCameraRrrEstimator` | RTK raw + IMU + Camera | Raw-raw-raw (RRR) |

### Key Abstractions

- **`BackendId`** ([include/gici/estimate/backend_id.h](include/gici/estimate/backend_id.h)): 64-bit packed ID encoding parameter type, timestamp bundle ID, GNSS system/PRN, or landmark track ID. Use factory functions (`createGnssPoseId`, `createLandmarkId`, etc.) — never construct raw IDs.
- **`Graph`** ([include/gici/estimate/graph.h](include/gici/estimate/graph.h)): Thin wrapper over `ceres::Problem`. Manages parameter blocks and residual blocks keyed by `BackendId`.
- **`EstimatorDataCluster`**: Union-like struct carrying exactly one populated sensor measurement (GNSS, IMU, image, frame bundle, or solution) dispatched from the queue to `addMeasurement()`.
- **`Solution`**: Output struct with timestamp, pose (ENU, quaternion), velocity, covariance (15×15), and GNSS status (Single/Float/Fixed).

### YAML Config Structure

```yaml
stream:
  streamers:
    - tag: str_gnss_rov       # unique ID referenced by formators/estimators
      type: post-file
      ...
  formators:
    - tag: fmt_gnss_rov
      input_tags: [str_gnss_rov]
      type: gnss-rinex
      ...

estimate:
  - tag: est_rtk_imu_tc
    type: rtk_imu_tc           # maps to RtkImuTcEstimator
    input_tags: [fmt_gnss_rov, fmt_gnss_ref, fmt_gnss_eph, fmt_imu]
    str_gnss_rov_roles: [rover]
    str_gnss_ref_roles: [reference]
    str_gnss_eph_roles: [ephemeris]
    str_imu_roles: [major]
    output_tags: [fmt_solution]
    rtk_imu_tc_options: ...
    gnss_estimator_base_options: ...
    imu_estimator_base_options: ...
    estimator_base_options: ...
```

### Coordinate Frames

- **W-frame**: Local ENU, origin anchored at the first GNSS fix. `point->pos()` values are meters in this frame.
- **T_B_C** / **T_C_B**: Extrinsic transform between IMU body frame (B) and camera frame (C). Direction matters — check usage at call site.
- **`delay_imu_cam`**: IMU-to-camera time offset in seconds (positive = IMU leads camera).

### Vision Module Notes

- **Keyframe selection** ([src/vision/feature_handler.cpp](src/vision/feature_handler.cpp)): Triggered by disparity, translation distance, rotation angle, or time fallback. `kfselect_min_disparity_time_based` guards the time-fallback path to prevent zero-parallax initialization when the vehicle is stopped.
- **Landmark initialization**: Requires minimum pixel disparity (`min_disparity_init_landmark`), metric translation (`min_translation_init_landmark`), and parallax angle check before triangulation.
- **Visual initialization in SRR** ([src/fusion/gnss_imu_camera_srr_estimator.cpp](src/fusion/gnss_imu_camera_srr_estimator.cpp)): Two keyframes + current GNSS/IMU state are used to bootstrap landmarks at metric scale. Deferred if GNSS or IMU has not yet converged.
- **`num_features_`** debug counter: Tracks features currently tracked; useful for diagnosing visual tracking degradation.

## Important Configuration Parameters

| Parameter | Effect |
|---|---|
| `kfselect_min_disparity_time_based` | Minimum pixel disparity for time-triggered keyframes (prevents stop-state triangulation failures) |
| `min_disparity_init_landmark` | Minimum disparity to initialize a new landmark |
| `min_translation_init_landmark` | Minimum camera translation (m) to initialize landmarks |
| `imu_estimator_base_options.car_motion` | Enables NHC (non-holonomic constraint) + HMC for ground vehicles |
| `imu_estimator_base_options.use_zupt` | Zero-velocity update when stopped |
| `estimator_base_options.max_iteration` / `max_solver_time` | Ceres solver budget |
| `ambiguity_resolution_options.ratio` | LAMBDA AR acceptance ratio |
| `visual_estimator_base_options.max_features_per_frame` | Feature budget per keyframe |

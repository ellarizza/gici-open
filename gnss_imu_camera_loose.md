# Codebase Execution Map: `post_DGNSS_SRR.yaml`

This document traces every function executed when GICI runs with `option/mini_car/post_DGNSS_SRR.yaml`. The config defines two chained estimators: a standalone DGNSS estimator whose position/velocity solution feeds a GNSS + IMU + Camera **Semi-tight Raw-Raw (SRR)** estimator.

---

## Pipeline Overview

```
/data/0428/rover.obs  ──┐
/data/0428/base.obs   ──┤─► DgnssEstimator ──► dgnss_zupt_thres.txt (NMEA)
/data/0428/base.nav   ──┘        │
                                  └─► GnssImuCameraSrrEstimator ──► dgnss_imu_camera_zupt_thres.txt (NMEA)
/data/0428/imu.bin   ────────────────────────────────────►
/data/0428/left.bin  ────────────────────────────────────►  (640×360 mono, image-pack)
```

**Thread count (post-file replay mode):**  
1 FilesReading + 1 DGNSS estimating + 3 SRR estimating (image frontend + measurement addin + backend) + 2 output Streaming = ~7 threads.

> The SRR estimator uses `MultiSensorEstimating` (3-thread variant) even in post-file mode because it has a camera. The DGNSS estimator uses `MultiSensorSingleThreadEstimating`.

---

## 1. Entry Point and Configuration

The entry point (`main`), YAML parsing (`NodeOptionHandle`), type mapping, and `NodeHandle` initialization are identical to the LC pipeline. Refer to `gnss_imu_loose.md` §1–3 for those details.

#### Key differences in NodeOptionHandle for this config:

| Tag | Kind | Type | Details |
|-----|------|------|---------|
| `str_camera_left` | Streamer | post-file | `/data/0428/left.bin`, `image-pack`, 640×360, buffer_length=230912 |
| `str_dgnss_solution_file` | Streamer | file output | `/workspace/output/0428/dgnss_zupt_thres.txt` |
| `str_dgnss_srr_solution_file` | Streamer | file output | `/workspace/output/0428/dgnss_imu_camera_zupt_thres.txt` |
| `est_gnss_imu_camera_srr` | Estimator | `gnss_imu_camera_srr` | inputs: camera(mono), imu(major), est_dgnss(position_and_velocity) |

#### Type mapping (from `src/utility/option.cpp`):

| YAML `type` | `EstimatorType` enum | Concrete class |
|-------------|---------------------|----------------|
| `"dgnss"` | `EstimatorType::Dgnss` | `DgnssEstimator` |
| `"gnss_imu_camera_srr"` | `EstimatorType::GnssImuCameraSrr` | `GnssImuCameraSrrEstimator` |

---

## 2. Thread Model

| Thread | Class | Rate | Role |
|--------|-------|------|------|
| FilesReading | `FilesReading` | replay speed × real-time | Reads RINEX, IMU, image-pack; dispatches to estimators |
| DGNSS estimator | `MultiSensorSingleThreadEstimating` | driven by data | Runs `DgnssEstimator` |
| SRR image frontend | (sub-thread of `MultiSensorEstimating`) | 1 kHz poll | Detects/tracks features, selects keyframes |
| SRR measurement addin | (sub-thread of `MultiSensorEstimating`) | 1 kHz poll | Buffers and time-aligns incoming measurements |
| SRR backend | (sub-thread of `MultiSensorEstimating`) | 1 kHz poll | Optimization, marginalization, output |
| Output-0 | `Streaming` | 5 ms loop | Writes `dgnss_zupt_thres.txt` |
| Output-1 | `Streaming` | 5 ms loop | Writes `dgnss_imu_camera_zupt_thres.txt` |

---

## 3. SRR Estimator Construction

### `MultiSensorEstimating::MultiSensorEstimating()` — `src/fusion/multisensor_estimating.cpp:25`

**Signature:** `MultiSensorEstimating::MultiSensorEstimating(const NodeOptionHandlePtr& nodes, size_t i_estimator)`

For `EstimatorType::GnssImuCameraSrr`, the constructor:

| Step | Action |
|------|--------|
| 1 | Load `gnss_imu_camera_srr_options_` from YAML (`max_keyframes=10`, `min_yaw_std_init_visual=10.0`) |
| 2 | Load `gnss_imu_init_options_` (slow_motion=0.05s, dynamic=0.5s, min_acceleration=0.5) |
| 3 | Load `visual_estimator_base_options_` (feature_error_std=10.0, stable_feature_error_std=1.0, min_observation_stable=20, landmark_outlier_rejection_threshold=2.0, diverge thresholds) |
| 4 | Load `imu_base_options_` (IMU noise params, car_motion=true, body_to_imu_rotation=[180,0,90], use_zupt=true, zupt_duration=0.5) |
| 5 | Load `feature_handler_options_` (camera intrinsics/distortion, T_B_C extrinsics, keyframe thresholds, feature detector cell_size=25) |
| 6 | Call `ImuEstimatorBase::rotateImuToBody()` — rotate IMU noise/extrinsics to body frame using `body_to_imu_rotation` |
| 7 | Create `FeatureHandler(feature_handler_options_)` |
| 8 | Create `GnssImuCameraSrrEstimator(srr_opts, init_opts, gnss_loose_opts, visual_opts, imu_opts, base_opts)` |
| 9 | Register `FeatureHandler` as the visual frontend: `estimator_->setFeatureHandler(feature_handler_)` |

### `GnssImuCameraSrrEstimator::GnssImuCameraSrrEstimator()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:14`

**Signature:**
```cpp
GnssImuCameraSrrEstimator::GnssImuCameraSrrEstimator(
  const GnssImuCameraSrrEstimatorOptions& options,
  const GnssImuInitializerOptions& init_options,
  const GnssLooseEstimatorBaseOptions& gnss_loose_base_options,
  const VisualEstimatorBaseOptions& visual_base_options,
  const ImuEstimatorBaseOptions& imu_base_options,
  const EstimatorBaseOptions& base_options)
```

**Inherits (virtual multiple inheritance):**  
`GnssLooseEstimatorBase` + `VisualEstimatorBase` + `ImuEstimatorBase` → `EstimatorBase`

**Initializes:**
- `states_` — deque with one empty State
- `gnss_solution_measurements_` — deque with one empty GnssSolution
- `frame_bundles_` — deque with one `nullptr`
- `visual_initialized_ = false`
- `gnss_imu_initializer_` — new `GnssImuInitializer(init_options, ...)`
- `type_ = EstimatorType::GnssImuCameraSrr`

---

## 4. FilesReading: Image Decoding

### `FilesReading::run()` — image-pack branch

When reading `str_camera_left` (format: `image-pack`, buffer_length=230912):

| Step | Action | Output |
|------|--------|--------|
| 1 | `streamer_->read(buf_, 230912)` | Raw bytes: 640×360 = 230400 pixels + 512 header |
| 2 | `ImagePackFormator::decode(buf, size, data_cluster_vec)` | Decodes timestamp + raw pixel data → `cv::Mat` (grayscale, 640×360) |
| 3 | `EstimatorDataCluster` with `image` populated | `image_role = CameraRole::Mono` |
| 4 | Route to `est_gnss_imu_camera_srr` via `ImageDataIntegration` callback | |

---

## 5. Measurement Routing in MultiSensorEstimating

### `MultiSensorEstimating::estimatorDataCallback()` — `src/fusion/multisensor_estimating.cpp:494`

**Signature:** `void estimatorDataCallback(const EstimatorDataCluster& data)`

Routes incoming data to appropriate buffer:

| Data type | Handler |
|-----------|---------|
| IMU (`imu_role = Major`) | `handleTimePropagationSensors()` → directly to `addMeasurement()` in the addin thread |
| Camera (`image_role = Mono`) | `handleFrontendSensors()` → pushed to `image_frontend_measurements_` |
| DGNSS solution (`solution_role = position_and_velocity`) | `handleNonTimePropagationSensors()` → time-aligned, pushed to `measurements_` |

### `MultiSensorEstimating::handleFrontendSensors()` — `src/fusion/multisensor_estimating.cpp`

**Signature:** `void handleFrontendSensors(const EstimatorDataCluster& measurement)`

- Packs the `cv::Mat` and timestamp into `image_frontend_measurements_` deque
- Protected by `mutex_image_input_`
- Does NOT call the estimator directly — the image frontend thread picks it up

---

## 6. Image Frontend Thread

### `MultiSensorEstimating::runImageFrontend()` — `src/fusion/multisensor_estimating.cpp:904`

**Signature:** `void runImageFrontend()`

Loop (polls `image_frontend_measurements_` at 1 kHz):

| Step | Action | Detail |
|------|--------|--------|
| 1 | Pop image from `image_frontend_measurements_` | `cv::Mat` + timestamp |
| 2 | Try to get pose prior from backend | `estimator_->getPoseEstimateAt(timestamp, T_WS)` — may fail if backend not yet running |
| 3 | `feature_handler_->addImageBundle(imgs, timestamp, T_WSs_prior)` | Registers image + optional pose prior for tracking |
| 4 | `feature_handler_->processImageBundle()` | Detect/track features, select keyframes (see §7) |
| 5 | `frame_bundle = feature_handler_->getFrameBundle()` | Processed frame with landmarks, keypoint tracks |
| 6 | Pack into `EstimatorDataCluster(frame_bundle, tag)` | |
| 7 | `estimatorDataCallback(measurement)` | Push frame bundle to `measurement_addin_buffer_` |

**Frontend→backend synchronization:** The backend calls `updateFrameStateToFrontend()` after each optimization to push updated poses back to the FeatureHandler. The frontend uses these for rotation-prior tracking.

---

## 7. Feature Handler

### `FeatureHandler::processImageBundle()` — `src/vision/feature_handler.cpp:94`

**Signature:** `bool FeatureHandler::processImageBundle()`

Dispatches to mono or stereo pipeline. For mono (`str_camera_left` only):

### `FeatureHandler::processFrame()` — `src/vision/feature_handler.cpp:617`

| Step | Function | Action |
|------|----------|--------|
| 1 | `trackFeatures()` | Track existing landmarks with Lucas-Kanade optical flow |
| 2 | `detectFeatures(curFrame())` | Detect new FAST corners to fill budget (default 120) |
| 3 | `needKeyFrame(last_kf, curFrame())` | Evaluate keyframe criteria |
| 4 | If IS keyframe: `setKeyFrame(curFrames())` | Set keyframe flag, add to map |

### `FeatureHandler::trackFeatures()` — `src/vision/feature_handler.cpp:270`

**Signature:** `void FeatureHandler::trackFeatures()`

| Step | Action |
|------|--------|
| 1 | If backend has pose for current and previous frame: compute rotation prior `q_cur_ref = (T_WC_cur⁻¹ × T_WC_ref).quaternion()` |
| 2 | `tracker_->track(last_frame, cur_frame, detector_->grid_, q_cur_ref)` — pyramid LK optical flow with affine warp |
| 3 | `addObservation(cur_frame)` — link current pixel positions to existing `Point` objects (landmarks) |

**Inputs:** `last_frame` (previous frame with known feature positions), `cur_frame` (new frame)  
**Output:** `cur_frame->px_vec_` updated with tracked positions, `cur_frame->track_id_vec_` populated

### `FeatureHandler::detectFeatures()` — `src/vision/feature_handler.cpp:243`

**Signature:** `void FeatureHandler::detectFeatures(const FramePtr& frame)`

| Step | Action |
|------|--------|
| 1 | Compute `max_n_features = max_features_per_frame (120) - current tracked count` |
| 2 | `detector_->detect(frame->img_pyr_, frame->getMask(), max_n_features, new_px, new_scores, new_levels, ...)` — FAST detector on 4-level image pyramid, `cell_size=25` (one detection per 25×25 pixel cell) |
| 3 | `frame_utils::computeBearingVectors(new_px, *frame->cam(), &new_f)` — unproject pixels to unit vectors on unit sphere using calibration `[fx=259.9, fy=260.1, cx=318.4, cy=179.6]` + radial-tangential distortion |
| 4 | For each new feature: create `Point` object, call `landmark->addObservation(frame, idx)` |
| 5 | Set `frame->type_vec_[idx] = FeatureType::kCorner` |

**Output:** New landmarks added to `frame->track_id_vec_`, bearing vectors in `frame->f_vec_`

### `FeatureHandler::needKeyFrame()` — `src/vision/feature_handler.cpp:180`

**Signature:** `bool FeatureHandler::needKeyFrame(const FramePtr& last_kf, const FramePtr& frame)`

Evaluated in order; first true condition triggers a new keyframe:

| Priority | Condition | Threshold (from YAML) |
|----------|-----------|----------------------|
| 1 | First frame ever | — |
| 2 | Tracked feature count < minimum | `kfselect_min_numkfs` |
| 3 | Global scale initialized + rotation angle > threshold | `kfselect_min_angle = 5.0°` |
| 4 | Global scale initialized + translation > threshold | `kfselect_min_dist_metric = 0.5 m` |
| 5 | Global scale initialized + disparity > threshold | `kfselect_min_disparity = 15.0 px` |
| 6 | NOT scale initialized + disparity > threshold | `kfselect_min_disparity = 15.0 px` |
| 7 | Time since last keyframe > `kfselect_min_dt (1.0 s)` AND disparity > `kfselect_min_disparity_time_based (10.0 px)` | Guards against stop-state triangulation failures |

**Output:** `true` if new keyframe should be created

### `FeatureHandler::initializeLandmarks()` — `src/vision/feature_handler.cpp:500`

**Signature:** `void FeatureHandler::initializeLandmarks(const FramePtr& keyframe)`

Called at every new keyframe to triangulate previously uninitialized features:

| Step | Action | Gate |
|------|--------|------|
| 1 | For each feature in keyframe | |
| 2 | Skip if already `isSeed()` or `isOutlier()` | |
| 3 | Find last keyframe that also observed this landmark | Scan backwards through landmark observations |
| 4 | Compute pixel disparity between ref and cur keyframe | Must be ≥ `min_disparity_init_landmark (10.0 px)` |
| 5 | Compute camera translation between ref and cur | Must be ≥ `min_translation_init_landmark (1.0 m)` |
| 6 | Compute parallax angle | Must be ≥ 1.0° |
| 7 | `depthFromTriangulation(T_cur_ref, f_ref, f_cur, &depth)` | Linear triangulation |
| 8 | `landmark->pos_ = ref_frame->T_world_cam() * (f_ref * depth)` | Set 3D position in world frame |
| 9 | Change feature type to `FeatureType::kSeed` (initialized) | |

**Output:** Selected landmarks now have valid 3D positions and type `kSeed`

---

## 8. GNSS/IMU Initialization

The initializer for SRR uses the same `GnssImuInitializer` class as LC but with much tighter time windows (from YAML):

```yaml
gnss_imu_initializer_options:
  time_window_length_slow_motion: 0.05   # 50 ms static (vs 1.0 s in LC)
  time_window_length_dynamic_motion: 0.5  # 0.5 s dynamic (vs 2.0 s in LC)
  min_acceleration: 0.5                   # 0.5 m/s² threshold (vs 0.02 in LC)
  gnss_extrinsics: [-0.125, 0.0, -0.475] # GNSS antenna → IMU body offset
```

The tighter windows mean SRR converges faster but requires more vehicle motion.

### `GnssImuInitializer::addMeasurement()` — `src/fusion/gnss_imu_initializer.cpp:44`

Same as LC. See `gnss_imu_loose.md §11` for full details.

### `GnssImuCameraSrrEstimator::setInitializationResult()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:160`

**Signature:** `void setInitializationResult(const GnssImuInitializer& initializer)`

- Calls `initializer.arrangeToEstimator(window_length=10, ...)` — trim states to fit window
- Copies states into `states_`, sets `gnss_extrinsics_id_`
- Sets `can_compute_covariance_ = true`

**After this point:** GNSS/IMU is converged. The estimator now accumulates images for visual initialization.

---

## 9. Visual Initialization

### `GnssImuCameraSrrEstimator::visualInitialization()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:190`

**Signature:** `bool GnssImuCameraSrrEstimator::visualInitialization(const FrameBundlePtr& frame_bundle)`

**Called for every frame bundle AFTER GNSS/IMU converged but BEFORE `visual_initialized_`.**

| Step | Action |
|------|--------|
| 1 | Store current GNSS/IMU solution in `init_solution_store_` |
| 2 | If frame is keyframe: add to `init_keyframes_` (keep at most 2) |
| 3 | If `init_keyframes_.size() < 2`: return false (need 2 keyframes) |
| 4 | Check yaw uncertainty: `std_yaw = sqrt(covariance(5,5))`. If `std_yaw > min_yaw_std_init_visual (10.0°) × D2R`: return false |
| 5 | For each of the 2 keyframes: find nearest solution in `init_solution_store_`, then `imuIntegration(solution_t, kf_t, T_WS, speed_and_bias)` to refine pose to exact keyframe timestamp |
| 6 | `feature_handler_->initializeLandmarks(init_keyframes_.back()->at(0))` — triangulate landmarks between the 2 keyframes |
| 7 | `feature_handler_->setGlobalScaleInitialized()` — enable metric keyframe selection thresholds |
| 8 | `addImageMeasurementAndState(init_keyframes_.front(), sb_front)` |
| 9 | `addImageMeasurementAndState(init_keyframes_.back(), sb_back)` |
| 10 | `visual_initialized_ = true` |
| 11 | Return true |

**Output:** Two camera states with triangulated landmarks added to the optimization graph. From this point on, all incoming frames are processed in the main loop.

---

## 10. Main Estimation Loop — `addMeasurement()`

### `GnssImuCameraSrrEstimator::addMeasurement()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:43`

**Signature:** `bool GnssImuCameraSrrEstimator::addMeasurement(const EstimatorDataCluster& measurement)`

**Input:** `EstimatorDataCluster` containing one of: IMU, FrameBundle, or GnssSolution  
**Output:** `bool` — true only when a new state is complete and `estimate()` should be called

| Branch | Condition | Action | Returns |
|--------|-----------|--------|---------|
| Pre GNSS/IMU init | `!initializer_->finished()` | Feed to `GnssImuInitializer`, run `estimate()`, call `setInitializationResult()` | `false` |
| Post GNSS/IMU init, pre visual init: IMU | `measurement.imu != nullptr` | `addImuMeasurement(*imu)` | `false` |
| Post GNSS/IMU init, pre visual init: GNSS | `measurement.solution != nullptr` | `addGnssSolutionMeasurementAndState()` | `true` |
| Post GNSS/IMU init, pre visual init: image | `measurement.frame_bundle != nullptr` | `visualInitialization(frame_bundle)` | `true` if visual init completes |
| **Visual initialized: IMU** | `measurement.imu != nullptr` | `addImuMeasurement(*imu)` | `false` |
| **Visual initialized: GNSS** | `measurement.solution != nullptr` | `addGnssSolutionMeasurementAndState()` | `true` |
| **Visual initialized: image** | `measurement.frame_bundle != nullptr` | `addImageMeasurementAndState(frame_bundle, SpeedAndBias::Zero())` | `true` (if keyframe) |

---

## 11. Adding an Image State

### `GnssImuCameraSrrEstimator::addImageMeasurementAndState()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:122`

**Signature:** `bool GnssImuCameraSrrEstimator::addImageMeasurementAndState(const FrameBundlePtr& frame_bundle, const SpeedAndBias& speed_and_bias)`

**Input:** Processed `FrameBundlePtr` from FeatureHandler (after frontend)  
**Output:** `true` if state was added to graph

| Step | Action | Graph effect |
|------|--------|-------------|
| 1 | **Downsample non-keyframes:** if not keyframe and time since last < 0.1 s → return false | — |
| 2 | Create `BackendId` (type = cPose, bundle ID from timestamp) | — |
| 3 | `insertImuState(timestamp, pose_id)` OR `insertImuState(timestamp, pose_id, T_WS_prior, sb_prior, true)` | Adds pose (7) + speed/bias (9) parameter blocks; adds IMU preintegration residual connecting to previous state |
| 4 | **Camera extrinsics** (first time only): `addCameraExtrinsicsParameterBlock(bundle_id, T_imu_cam, cam_idx)` | Adds T_B_C as 7-param block; adds prior residual (tight std ≈ 0.001 m / 0.001 rad) |
| 5 | If keyframe AND visual initialized: update frame pose `curFrame()->set_T_w_imu(getPoseEstimate(state))` then `feature_handler_->initializeLandmarks(curFrame())` | Triangulates new landmarks |
| 6 | If keyframe: `addLandmarkParameterBlocksWithResiduals(curFrame())` | Adds 3D landmark parameters + reprojection errors for existing observations |
| 7 | `addReprojectionErrorResidualBlocks(state, curFrame())` | Adds 2D reprojection residuals for all features in this frame |

---

## 12. IMU State Insertion

### `ImuEstimatorBase::insertImuState()` — `src/imu/imu_estimator_base.cpp:507`

**Signature:**
```cpp
size_t ImuEstimatorBase::insertImuState(
  const double timestamp,
  const BackendId& backend_id,
  const Transformation& T_WS_prior = Transformation(),
  const SpeedAndBias& speed_and_bias_prior = SpeedAndBias::Zero(),
  const bool use_prior = false)
```

Four cases depending on where the new timestamp falls in the existing state window:

| Case | Condition | Action |
|------|-----------|--------|
| A: Overlap | State at this timestamp already exists | Return existing state index (mark overlapped) |
| B: Before window | `timestamp ≤ oldestState().timestamp` | `use_prior` must be true; push to front; add IMU factor to next state |
| C: After window | `timestamp ≥ latestState().timestamp` | Propagate from last state via IMU (or use prior); push to back; add IMU factor from previous |
| D: Inside window | Between two existing states | Propagate; insert between them; remove old IMU factor; add two new IMU factors |

**In every case:** `graph_->addParameterBlock(pose_id, 7)` + `graph_->addParameterBlock(sb_id, 9)`  
**IMU factor added:** `graph_->addResidualBlock(ImuError, nullptr, {pose_i, sb_i, pose_j, sb_j})` — 15-residual term

### `ImuEstimatorBase::getMotionFromEstimateAndImuIntegration()` — called inside `insertImuState`

**Signature:** `void getMotionFromEstimateAndImuIntegration(const State& from, double to_t, Transformation& T_WS, SpeedAndBias& sb)`

- Extracts pose and speed/bias from graph parameter blocks at `from`
- Integrates IMU samples between `from.timestamp` and `to_t` using `imuIntegration()`
- **Output:** `T_WS` and `sb` propagated forward to `to_t`

---

## 13. Landmark Parameters and Residuals

### `VisualEstimatorBase::addLandmarkParameterBlocksWithResiduals()` — `src/estimate/visual_estimator_base.cpp:45`

**Signature:** `void addLandmarkParameterBlocksWithResiduals(const FramePtr& frame)`

**Only called at keyframes.**

For each feature in the keyframe:

| Step | Gate / Action |
|------|--------------|
| 1 | Skip if not `isSeed()` (not triangulated yet) |
| 2 | Skip if already in graph (`in_ba_graph_ == true`) |
| 3 | Skip if first observation is at this keyframe (no prior baseline) |
| 4 | `graph_->addParameterBlock(landmark_id, HomogeneousPoint, pos_4d)` — landmark in homogeneous coords `[x, y, z, 1]` |
| 5 | Scan backward through landmark's observation history to find last 2 keyframes |
| 6 | For each of those keyframe observations: `addReprojectionErrorResidualBlock(state, frame, kp_idx)` |
| 7 | If < 2 observations found: remove parameter block (unreliable triangulation) |
| 8 | Mark `in_ba_graph_ = true`, add to `active_keyframes_` |

### `VisualEstimatorBase::addReprojectionErrorResidualBlock()` — `src/estimate/visual_estimator_base.cpp:119`

**Signature:** `ceres::ResidualBlockId addReprojectionErrorResidualBlock(const State& state, const FramePtr& frame, size_t kp_idx)`

| Step | Action |
|------|--------|
| 1 | `landmark_backend_id = createLandmarkId(frame->track_id_vec_[kp_idx])` |
| 2 | Check if this observation already registered (avoid duplicates) |
| 3 | Compute information matrix: `I = (1 / σ²) × Identity(2)` where `σ = 1.0 px` (stable, `num_observations > 20`) or `σ = 10.0 px` (new); scale up by `2^pyramid_level` |
| 4 | `ReprojectionError(cam, observed_px, sqrt_information)` — cost function with 2 residuals |
| 5 | `graph_->addResidualBlock(reprojection_error, cauchy_loss, {pose_id, landmark_id, extrinsics_id})` |
| 6 | Register in `landmarks_map_[landmark_id].observations` |
| 7 | Increment `num_observations_historical` |

**Residual formulation:**
```
point_cam  = T_C_B × T_W_B⁻¹ × landmark_world
px_reproj  = cam.project(point_cam)   # pinhole + radial-tangential distortion
residual   = sqrt_information × (px_reproj - px_observed)
```
**Cost function type:** `SizedCostFunction<2, 7, 4, 7>` — 2 residuals, 3 parameter blocks (pose T_WB×7, landmark×4, extrinsics T_CB×7)  
**Loss function:** Cauchy (robust to outliers)

---

## 14. Adding a GNSS State

### `GnssImuCameraSrrEstimator::addGnssSolutionMeasurementAndState()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:85`

**Signature:** `bool GnssImuCameraSrrEstimator::addGnssSolutionMeasurementAndState(const GnssSolution& measurement)`

**Input:** `GnssSolution` from `DgnssEstimator` (position + velocity + covariance + DGNSS status)

| Step | Action | Graph effect |
|------|--------|-------------|
| 1 | Create `BackendId` (type = gPose, epoch from timestamp) | — |
| 2 | `insertImuState(timestamp, pose_id)` | Pose + speed/bias blocks + IMU factor |
| 3 | `addGnssPositionResidualBlock(gnss_solution, state)` | GNSS position constraint: `residual = pos_est - pos_meas`, weighted by DGNSS covariance |
| 4 | `addGnssVelocityResidualBlock(gnss_solution, state, angular_velocity)` | GNSS velocity constraint: `residual = vel_est - vel_meas` |
| 5 | `addZUPTResidualBlock(state)` | Zero-velocity constraint (if static detected, see §16) |
| 6 | If `car_motion`: `addHMCResidualBlock(state)` | Heading measurement constraint: velocity direction = yaw |
| 7 | If `car_motion`: `addNHCResidualBlock(state)` | Non-holonomic constraint: lateral + vertical velocity = 0 |

**Output:** `true` → triggers `estimate()` call

---

## 15. Optimization

### `GnssImuCameraSrrEstimator::estimate()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:250`

**Signature:** `bool GnssImuCameraSrrEstimator::estimate()`

| Step | Action |
|------|--------|
| 1 | `optimize()` — Ceres solver (`dense_schur`, `dogleg`, max 5 iterations, 20ms time limit) |
| 2 | Log iteration count, initial/final cost, state type (cPose/gPose), fix status |
| 3 | `updateLandmarks()` — copy optimized 3D positions from graph parameter blocks back to `landmark->pos_` in the FeatureHandler map |
| 4 | `updateFrameStateToFrontend(state, curFrame())` — push updated pose `T_WS` to `curFrame()->T_w_imu_` so next frontend tracking benefits from latest estimate |
| 5 | `n_repr = numReprojectionError(curFrame())` — count active reprojection residuals |
| 6 | `rejectReprojectionErrorOutlier(curFrame())` — for each residual: evaluate cost, threshold at `landmark_outlier_rejection_threshold (2.0 px)` (de-normalized), remove if exceeded |
| 7 | Track continuous rejection ratio: `ratio = rejected / total`. If `ratio > diverge_max_reject_ratio (0.5)`: increment `num_continuous_reject_visual_`. If `> diverge_min_num_continuous_reject (10)`: set `status_ = Diverged` |
| 8 | `marginalization(new_state_type)` — prune old states (see §16) |
| 9 | `shiftMemory()` — push new empty state, trim `gnss_solution_measurements_` to 2, trim `frame_bundles_` to 2 |

---

## 16. ZUPT

### `ImuEstimatorBase::addZUPTResidualBlock()` — `src/imu/imu_estimator_base.cpp:443`

**Signature:** `void addZUPTResidualBlock(const State& state)`

**Detection — reads IMU samples within `zupt_duration (0.5 s)` before `state.timestamp`:**

| Check | Threshold (from YAML) | Axis |
|-------|-----------------------|------|
| Acceleration std dev | `zupt_max_acc_std = 0.3 m/s²` | x, y, z |
| Gyro std dev | (internal default) | x, y, z |
| Gyro median absolute | (internal default) | x, y, z |

If ALL checks pass (vehicle truly static):

| Action | Value |
|--------|-------|
| Create `ZuptError` cost function | target velocity = [0, 0, 0] |
| Velocity information | `1 / (zupt_sigma_zero_velocity)² = 1 / 0.01` (very tight, 0.1 m/s std) |
| Bias information | `1e-6` (loose — ZUPT should not constrain bias) |
| `graph_->addResidualBlock(ZuptError, nullptr, {pose_id, sb_id})` | 9-residual term |

**SRR vs LC difference:** Both use ZUPT for velocity. In SRR the camera also constrains pose, so ZUPT mainly prevents velocity drift during stops. LC has no camera so ZUPT carries more weight.

---

## 17. Marginalization

### `GnssImuCameraSrrEstimator::marginalization()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:342`

**Signature:** `bool GnssImuCameraSrrEstimator::marginalization(const IdType& type)`

Two paths depending on what state type was just added:

### Path A: `frameMarginalization()` — triggered when new state is a camera frame

| Step | Action |
|------|--------|
| 1 | **Remove non-keyframe states immediately** — erase state + all their reprojection residuals (no contribution to future) |
| 2 | Count remaining keyframe states |
| 3 | If `≤ max_keyframes (10) / 2` keyframes: no further marginalization |
| 4 | **Find oldest keyframe and all states before the second-oldest keyframe** |
| 5 | For each state to marginalize: collect pose + speed/bias + IMU factor + (for GNSS states) GNSS residuals into `marginalization_error_` |
| 6 | For each landmark visible by oldest keyframe: |
| | — If landmark has ≥ 2 other keyframe observations: marginalize only this observation (keep landmark in graph) |
| | — Otherwise: marginalize landmark + all its observations (remove from graph) |
| 7 | `applyMarginalization()` — compute Schur complement prior; add as single prior residual block |
| 8 | Remove marginalized parameter blocks from graph |

### Path B: `gnssMarginalization()` — triggered when new state is a GNSS state

| Branch | Condition | Action |
|--------|-----------|--------|
| Pre visual init | `!visual_initialized_` | Keep ≤ 10 GNSS states; marginalize oldest if exceeded |
| Post visual init | `visual_initialized_` | Call `sparsifyGnssStates()` |

### `GnssImuCameraSrrEstimator::sparsifyGnssStates()` — `src/fusion/gnss_imu_camera_srr_estimator.cpp:453`

**Signature:** `void sparsifyGnssStates()`

| Step | Action |
|------|--------|
| 1 | Count all gPose states |
| 2 | If `≤ 5`: no action |
| 3 | For each gPose state: count its neighbors (adjacent gPose states) |
| 4 | Erase the gPose state with the most neighbors (densest region), preserving first state for prior continuity |
| 5 | Remove its parameter blocks and residual blocks from graph |
| 6 | Reconnect IMU factor between its neighbors |

**Goal:** Maintain ≤ 5 GNSS states spread through time to avoid graph bloat without losing GNSS constraint coverage.

---

## 18. Solution Output

After `estimate()`, the backend thread calls:

### `MultiSensorEstimating::updateSolution()` — `src/fusion/multisensor_estimating.cpp:544`

| Step | Call | Solution field |
|------|------|---------------|
| 1 | `estimator_->getPoseEstimateAt(ts, T_WS)` | `solution_.pose` (position in ENU + quaternion) |
| 2 | `estimator_->getSpeedAndBiasEstimateAt(ts, sb)` | `solution_.speed_and_bias` |
| 3 | `GnssLooseEstimatorBase::getSolutionStatus()` | `solution_.status` (DGNSS) |
| 4 | `estimator_->getCovarianceAt(ts, cov)` | `solution_.covariance` (15×15) |

Then `EstimatingBase::outputSolution(solution)` → `NmeaFormator::encode()` → `Streaming::write()` → `/workspace/output/0428/dgnss_imu_camera_zupt_thres.txt`

---

## 19. Full Call Chains

### DGNSS Estimator (same as LC, ~1 Hz)

See `gnss_imu_loose.md §15` — identical path.

### SRR Image Frontend Pipeline (per image frame, ~10 Hz input)

```
FilesReading::run()
 └─ ImagePackFormator::decode(buf, 230912)               → cv::Mat (640×360) + timestamp
    └─ ImageDataIntegration callback
       └─ MultiSensorEstimating::estimatorDataCallback()
          └─ handleFrontendSensors()                     → push to image_frontend_measurements_

MultiSensorEstimating::runImageFrontend() [1 kHz poll]
 └─ estimator_->getPoseEstimateAt(timestamp, T_WS)       → rotation prior (may be unavailable)
 └─ feature_handler_->addImageBundle(imgs, t, T_WSs)     → register image + optional prior
 └─ feature_handler_->processImageBundle()
    └─ processFrame()
       ├─ trackFeatures()
       │  ├─ compute rotation prior q_cur_ref
       │  ├─ tracker_->track(last, cur, grid, q_prior)   → LK optical flow per feature
       │  └─ addObservation(cur_frame)                   → link px to landmarks
       ├─ detectFeatures(curFrame())
       │  ├─ FAST detector on 4-level pyramid
       │  ├─ computeBearingVectors()                     → unproject to unit sphere
       │  └─ create Point + addObservation per feature
       └─ needKeyFrame()                                 → evaluate 7-priority criteria
          └─ [if keyframe] setKeyFrame()
             └─ add to map, mark frame->isKeyframe_=true
 └─ feature_handler_->getFrameBundle()
    └─ estimatorDataCallback(frame_bundle)               → push to measurement_addin_buffer_
```

### SRR Backend Pipeline — GNSS state (per DGNSS solution, ~1 Hz)

```
MultiSensorEstimating::runMeasurementAddin()
 └─ handleNonTimePropagationSensors(gnss_solution)       → time-align, push to measurements_

MultiSensorEstimating::runBackend() / processEstimator()
 └─ GnssImuCameraSrrEstimator::addMeasurement(gnss_cluster)
    └─ addGnssSolutionMeasurementAndState(gnss_solution)
       ├─ insertImuState(t, gPose_id)
       │  ├─ getMotionFromEstimateAndImuIntegration()    → propagate pose via IMU
       │  ├─ graph_->addParameterBlock(pose_id, 7)
       │  ├─ graph_->addParameterBlock(sb_id, 9)
       │  └─ graph_->addResidualBlock(ImuError, ...)     → 15-residual IMU factor
       ├─ addGnssPositionResidualBlock()                 → 3-residual GNSS pos
       ├─ addGnssVelocityResidualBlock()                 → 3-residual GNSS vel
       ├─ addZUPTResidualBlock()                         → 9-residual (if static)
       ├─ addHMCResidualBlock()                          → heading constraint
       └─ addNHCResidualBlock()                          → lateral/vertical vel = 0
    └─ estimate()
       ├─ optimize()                                     → Ceres dense_schur dogleg ≤5 iter
       ├─ updateLandmarks()                              → 3D pos back to FeatureHandler
       ├─ updateFrameStateToFrontend()                   → pose back to frontend
       ├─ rejectReprojectionErrorOutlier()               → remove residuals > 2.0 px
       ├─ check divergence
       └─ gnssMarginalization()
          └─ sparsifyGnssStates()                        → keep ≤5 gPose states
```

### SRR Backend Pipeline — Camera keyframe (per keyframe, variable rate)

```
MultiSensorEstimating::runMeasurementAddin()
 └─ handleNonTimePropagationSensors(frame_bundle)

MultiSensorEstimating::runBackend() / processEstimator()
 └─ GnssImuCameraSrrEstimator::addMeasurement(image_cluster)
    ├─ [pre visual init] visualInitialization(frame_bundle)
    │  ├─ store solution in init_solution_store_
    │  ├─ collect 2 keyframes in init_keyframes_
    │  ├─ check yaw std < 10° × D2R
    │  ├─ imuIntegration(sol_t → kf_t, T_WS, sb)        → exact pose at keyframe time
    │  ├─ initializeLandmarks(kf2)                       → triangulate between kf1/kf2
    │  ├─ setGlobalScaleInitialized()
    │  ├─ addImageMeasurementAndState(kf1, sb1)
    │  └─ addImageMeasurementAndState(kf2, sb2)
    │
    └─ [post visual init] addImageMeasurementAndState(frame_bundle, zero_sb)
       ├─ downsample non-keyframes (< 0.1 s gap → skip)
       ├─ insertImuState(t, cPose_id)                    → pose + sb + IMU factor
       ├─ addCameraExtrinsicsParameterBlock(T_B_C)       → first time only
       ├─ curFrame()->set_T_w_imu(getPoseEstimate())
       ├─ initializeLandmarks(curFrame())                → triangulate new landmarks
       ├─ addLandmarkParameterBlocksWithResiduals()
       │  └─ for each seed feature:
       │     ├─ graph_->addParameterBlock(landmark_id, HomogeneousPoint, pos_4d)
       │     └─ addReprojectionErrorResidualBlock() × last 2 kf observations
       │        └─ ReprojectionError(cam, px_obs, sqrt_info)
       │           → graph_->addResidualBlock(..., cauchy_loss, {pose,landmark,extrinsics})
       └─ addReprojectionErrorResidualBlocks(state, curFrame())
                                                         → reprojection for all tracked features

    └─ estimate()
       ├─ optimize()
       ├─ updateLandmarks()
       ├─ updateFrameStateToFrontend()
       ├─ rejectReprojectionErrorOutlier()
       ├─ check divergence
       └─ frameMarginalization()
          ├─ erase non-keyframe states immediately
          └─ if > 5 keyframes:
             ├─ collect oldest kf states into marginalization_error_
             ├─ for each landmark of oldest kf: partial or full marginalization
             └─ applyMarginalization()                   → Schur complement prior residual
```

---

## 20. Key Residual Formulations

| Residual | Dimension | Connected Parameters | Formulation |
|----------|-----------|---------------------|-------------|
| `ImuError` | 15 | `{pose_i×7, sb_i×9, pose_j×7, sb_j×9}` | Pre-integrated IMU delta vs. estimated delta |
| `ReprojectionError` | 2 | `{pose×7, landmark×4, extrinsics×7}` | `cam.project(T_CB⁻¹ × T_WB⁻¹ × p_W) − px_obs`, Cauchy loss |
| `GnssPositionError` | 3 | `{pose×7}` | `p_est − p_meas`, weighted by DGNSS covariance |
| `GnssVelocityError` | 3 | `{pose×7, sb×9}` | `v_est − v_meas`, weighted by DGNSS covariance |
| `ZuptError` | 9 | `{pose×7, sb×9}` | `v_est − 0`, tight on velocity (σ=0.1 m/s), loose on bias |
| `HmcError` | 1 | `{pose×7, sb×9}` | `yaw_from_velocity − yaw_estimated` |
| `NhcError` | 2 | `{pose×7, sb×9}` | `v_lateral = 0`, `v_vertical = 0` in body frame |
| `CameraExtrinsicsError` | 6 | `{extrinsics×7}` | `T_est − T_prior`, tight prior (σ≈0.001 m / 0.001 rad) |
| `MarginalizationError` | variable | kept states | `sqrt(Λ_prior) × (x − x_lin)` — Schur complement prior |

---

## 21. State Window Composition (Typical, Post Visual Init)

```
states_ deque during active estimation:

[ gPose_t0 ]──IMU──[ gPose_t1 ]──IMU──[ cPose_kf1 ]──IMU──[ cPose_kf2 ]──IMU──[ gPose_t5 ]
                                            │                    │
                                        Reprojection         Reprojection
                                        errors (M            errors (M
                                        landmarks)           landmarks)
                                            │                    │
                                        Landmark_1..M (shared between keyframes)

Marginalization prior (replaces everything before 2nd-oldest keyframe)
```

**Parameter count estimate (per epoch):**
- 2 gPose × (7 pose + 9 sb) = 32
- 5 cPose × (7 pose + 9 sb) = 80
- Camera extrinsics = 7
- Landmarks: up to 120 × 4 = 480
- **Total ≈ 600 parameters** in the active graph

---

## 22. Differences: SRR vs LC

| Aspect | SRR (`gnss_imu_camera_srr`) | LC (`gnss_imu_lc`) |
|--------|----------------------------|-------------------|
| **Visual frontend** | 3-thread `MultiSensorEstimating` (image thread separate) | 1-thread `MultiSensorSingleThreadEstimating` |
| **Camera** | Mono (640×360), `T_B_C` extrinsic calibrated | None |
| **Landmark parameters** | Homogeneous 3D points in graph | None |
| **Reprojection errors** | Yes — 2D pixel residuals with Cauchy loss | None |
| **Visual init** | Required: 2 keyframes + yaw convergence | N/A |
| **Marginalization** | Frame-based (keyframe + GNSS sparsification) | Oldest state pruning (window = 3) |
| **GNSS states** | Up to 5 (sparsified after visual init) | Up to `max_window_length = 3` |
| **Keyframe window** | Up to `max_keyframes = 10` | N/A |
| **Initialization speed** | Fast (slow_motion=0.05 s, dynamic=0.5 s) | Slower (1.0 s / 2.0 s) |
| **ZUPT threshold** | `zupt_max_acc_std = 0.3` | Not set (uses default) |
| **Expected accuracy** | Better (cm in good conditions) | Moderate (depends on DGNSS quality) |

---

## 23. File Index

| File | Role |
|------|------|
| [src/gici_main.cpp](src/gici_main.cpp) | Entry point |
| [src/utility/node_option_handle.cpp](src/utility/node_option_handle.cpp) | YAML parsing, node validation |
| [src/utility/option.cpp](src/utility/option.cpp) | Type string → enum conversions |
| [src/stream/node_handle.cpp](src/stream/node_handle.cpp) | Thread instantiation, pipeline binding |
| [src/stream/files_reading.cpp](src/stream/files_reading.cpp) | Post-file replay, timestamp sync |
| [src/stream/streaming.cpp](src/stream/streaming.cpp) | Output file writing |
| [src/fusion/multisensor_estimating.cpp](src/fusion/multisensor_estimating.cpp) | 3-thread orchestration, image frontend, measurement routing |
| [src/estimate/estimator_base.cpp](src/estimate/estimator_base.cpp) | Ceres graph, marginalization, covariance |
| [src/estimate/graph.cpp](src/estimate/graph.cpp) | Ceres problem wrapper |
| [src/gnss/dgnss_estimator.cpp](src/gnss/dgnss_estimator.cpp) | DD pseudorange estimator |
| [src/fusion/gnss_imu_camera_srr_estimator.cpp](src/fusion/gnss_imu_camera_srr_estimator.cpp) | SRR main estimator: visual init, GNSS+IMU+camera fusion |
| [src/fusion/gnss_imu_initializer.cpp](src/fusion/gnss_imu_initializer.cpp) | Static + dynamic GNSS/IMU initialization |
| [src/vision/feature_handler.cpp](src/vision/feature_handler.cpp) | Feature detection, LK tracking, keyframe selection |
| [src/estimate/visual_estimator_base.cpp](src/estimate/visual_estimator_base.cpp) | Landmark parameters, reprojection error residuals, outlier rejection |
| [src/imu/imu_estimator_base.cpp](src/imu/imu_estimator_base.cpp) | `insertImuState`, IMU preintegration, ZUPT, car motion constraints |
| [include/gici/estimate/backend_id.h](include/gici/estimate/backend_id.h) | 64-bit parameter ID encoding |
| [include/gici/fusion/gnss_imu_camera_srr_estimator.h](include/gici/fusion/gnss_imu_camera_srr_estimator.h) | SRR estimator interface |
| [include/gici/vision/feature_handler.h](include/gici/vision/feature_handler.h) | FeatureHandler interface |

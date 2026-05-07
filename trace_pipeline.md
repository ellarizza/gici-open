# Pipeline Trace: `option/mini_car/post_DGNSS_SRR.yaml`

This document traces every major function call and data transformation from program startup through final NMEA output for the DGNSS + SRR configuration.

---

## 1. Startup

### 1.1 `main()` — [src/gici_main.cpp](src/gici_main.cpp)

```
main(argc, argv)
  YAML::LoadFile(argv[1])                 → yaml_node (full YAML tree)
  initializeSignalHandles()
  NodeOptionHandle(yaml_node)             → node_option_handle
  NodeHandle(node_option_handle)          → node_handle  [all threads created here]
  SpinControl::run()                      → unblocks all threads
  while (SpinControl::ok()) sleep(100ms)  → main loop
```

### 1.2 `NodeOptionHandle` — [src/utility/node_option_handle.cpp](src/utility/node_option_handle.cpp)

Parses the YAML and builds a tag → node map. For this config it produces:

**Streamers (7):**
| Tag | Type | Format |
|-----|------|--------|
| `str_gnss_rov` | post-file | gnss-rinex (`/data/0428/rover.obs`) |
| `str_gnss_ref` | post-file | gnss-rinex (`/data/0428/base.obs`) |
| `str_gnss_eph` | post-file | gnss-rinex (`/data/0428/base.nav`) |
| `str_imu` | post-file | imu-pack (`/data/0428/imu.bin`) |
| `str_camera_left` | post-file | image-pack (`/data/0428/left.bin`) |
| `str_dgnss_solution_file` | file (output) | — |
| `str_dgnss_srr_solution_file` | file (output) | — |

**Formators (2, both output/NMEA):**
- `fmt_dgnss_solution_file` → `str_dgnss_solution_file`
- `fmt_dgnss_srr_solution_file` → `str_dgnss_srr_solution_file`

**Estimators (2):**
- `est_dgnss` (type: `dgnss`) — inputs: rover[rover] + ref[reference] + eph[ephemeris]
- `est_gnss_imu_camera_srr` (type: `gnss_imu_camera_srr`) — inputs: camera[mono] + imu[major] + est_dgnss[position_and_velocity]

### 1.3 `NodeHandle` — [src/stream/node_handle.cpp](src/stream/node_handle.cpp)

No live streamers exist (all inputs are post-file), so `streamings_` is empty.

**Creates `FilesReading`** — 5 file readers:
```
FilesReading(nodes)
  str_gnss_rov     → RINEXReader   (/data/0428/rover.obs)
  str_gnss_ref     → RINEXReader   (/data/0428/base.obs)
  str_gnss_eph     → RINEXReader   (/data/0428/base.nav)
  str_imu          → IMUPackReader (/data/0428/imu.bin)
  str_camera_left  → ImagePackReader (/data/0428/left.bin)
```

**Creates 2 estimator wrappers** (post-file mode → `MultiSensorSingleThreadEstimating`):
```
MultiSensorSingleThreadEstimating(nodes, 0)   → wraps DgnssEstimator
MultiSensorSingleThreadEstimating(nodes, 1)   → wraps GnssImuCameraSrrEstimator
```

**Callback wiring (`bindPostFileToEstimator`):**
- `str_gnss_rov/ref/eph` → `GnssDataIntegration` → `est_dgnss.estimatorDataCallback`
- `str_imu` → `ImuDataIntegration` → `est_gnss_imu_camera_srr.estimatorDataCallback`
- `str_camera_left` → `ImageDataIntegration` → `est_gnss_imu_camera_srr.estimatorDataCallback`

**Estimator-to-estimator wiring (`bindEstimatorToEstimator`):**
- `est_dgnss` output solution → `SolutionDataIntegration` → `est_gnss_imu_camera_srr.estimatorDataCallback`

**Output wiring (`bindEstimatorToFormatorToStreamer`):**
- `est_dgnss` solution → `NmeaFormator(fmt_dgnss_solution_file)` → file `output/0428/dgnss.txt`
- `est_gnss_imu_camera_srr` solution → `NmeaFormator(fmt_dgnss_srr_solution_file)` → file `output/0428/dgnss_imu_camera.txt`

**Thread start order:**
```
files_reading_->start()       → thread: FilesReading::run()
estimatings_[0]->start()      → thread: est_dgnss loop
estimatings_[1]->start()      → thread: est_gnss_imu_camera_srr loop
SpinControl::run()            → all threads unblocked
```

---

## 2. Data Reading: `FilesReading::run()` — [src/stream/files_reading.cpp](src/stream/files_reading.cpp)

Reads all 5 files in synchronized time order. On each iteration:

```
FilesReading::run()
  for each epoch (sorted by timestamp):
    RINEXReader::get(str_gnss_rov, t)       → DataCluster{obs_t rover}
      → GnssDataIntegration::dataCallback()
    RINEXReader::get(str_gnss_ref, t)       → DataCluster{obs_t reference}
      → GnssDataIntegration::dataCallback()
    RINEXReader::get(str_gnss_eph, t)       → DataCluster{nav_t ephemeris}
      → GnssDataIntegration::dataCallback()
    IMUPackReader::get(str_imu, t)          → DataCluster{ImuMeasurement}
      → ImuDataIntegration::dataCallback()
    ImagePackReader::get(str_camera_left, t)→ DataCluster{cv::Mat}
      → ImageDataIntegration::dataCallback()
```

---

## 3. DGNSS Pipeline

### 3.1 RINEX → `GnssMeasurement` — [src/stream/formator.cpp](src/stream/formator.cpp) + [src/stream/data_integration.cpp](src/stream/data_integration.cpp)

```
RINEXFormator::decode(raw_bytes)
  readrnxh()          → parses RINEX header
  readrnxobsb()       → obs_t  (RTKLIB pseudorange/phase/Doppler per satellite)
  readrnxnavb()       → nav_t  (broadcast ephemeris)
  → DataCluster::GNSS { obs_t*, nav_t*, sta_t* }

GnssDataIntegration::dataCallback(DataCluster)
  GnssDataIntegration::handleGNSS(tag, gnss_data)
    for each satellite in obs_t:
      satposs()                          → satellite position/velocity/clock (RTKLIB)
      for each code-type observation:
        Observation {
          pseudorange  = obs_t.P[j]
          phaserange   = obs_t.L[j] * wavelength
          doppler      = obs_t.D[j] * wavelength
          SNR, LLI
        }
    → GnssMeasurement { timestamp, role(Rover|Reference), satellites{prn→Satellite} }
  EstimatorDataCluster{gnss=GnssMeasurement, gnss_role, timestamp}
  → estimator_callbacks_[est_dgnss](EstimatorDataCluster)
```

### 3.2 Measurement Alignment — [src/gnss/dgnss_estimator.cpp](src/gnss/dgnss_estimator.cpp)

```
DgnssEstimator::addMeasurement(EstimatorDataCluster)
  DifferentialMeasurementsAlign::add(measurement)
    → buffers rover and reference separately
  if DifferentialMeasurementsAlign::get(max_age, rov, ref):
    DgnssEstimator::addGnssMeasurementAndState(rov, ref)
```

### 3.3 State Construction — [src/gnss/dgnss_estimator.cpp](src/gnss/dgnss_estimator.cpp)

```
DgnssEstimator::addGnssMeasurementAndState(rov, ref)

  [1] SPP prior
      SppEstimator::addGnssMeasurementAndState(rov)
      SppEstimator::estimate()
      → position_prior, velocity_prior, frequency_prior
      curState().status = GnssSolutionStatus::Single

  [2] Store measurements
      curGnssRov() = rov  (with position_prior)
      curGnssRef() = ref

  [3] Double-difference pairs
      gnss_common::formPseudorangeDDPair(rov, ref, options)
        selects highest-elevation pivot satellite per GNSS system
        forms DD: (rov_i - rov_pivot) - (ref_i - ref_pivot) per satellite
      → GnssMeasurementDDIndexPairs

  [4] Add parameter blocks to Ceres graph
      addGnssPositionParameterBlock(bundle_id, position_prior)
      addGnssVelocityParameterBlock(bundle_id, velocity_prior)   ← estimate_velocity: true
      addFrequencyParameterBlocks(bundle_id, frequency_prior)

  [5] Add residual blocks
      addDdPseudorangeResidualBlocks(state, dd_pairs)
        for each DD pair: DdPseudorangeError residual
        outlier bound: max_pesudorange_error = 4.0 m
      addDopplerResidualBlocks(state)
        for each satellite: DopplerError residual

  [6] Remove old states (sliding window = 1 epoch for DGNSS)
      while states_.size() > 2: states_.pop_front()
```

### 3.4 Optimization — [src/estimate/estimator_base.cpp](src/estimate/estimator_base.cpp)

```
DgnssEstimator::estimate()
  loop:                                   ← FDE (fault detection & exclusion)
    EstimatorBase::optimize()
      ceres::Solver::Options {
        solver_type:               DENSE_SCHUR
        trust_region_strategy:     DOGLEG
        max_num_iterations:        10
        max_solver_time_in_seconds: 0.05
      }
      graph_->solve()                     → optimizes position, velocity, frequency
      updateCovariance()                  ← compute_covariance: true
    rejectPseudorangeOutlier(curState())  → removes satellite if residual > 4.0 m
    rejectDopplerOutlier(curState())
    if no outliers rejected: break
```

### 3.5 Solution Extraction — [src/fusion/multisensor_estimating.cpp](src/fusion/multisensor_estimating.cpp)

```
MultiSensorEstimating::outputSolution()
  estimator_->getPoseEstimateAt(t)         → Transformation (position + identity attitude)
  estimator_->getSpeedAndBiasEstimateAt(t) → velocity + receiver clock bias
  estimator_->getCovarianceAt(t)           → 15×15 covariance matrix
  gnss_estimator->getSolutionStatus()      → GnssSolutionStatus::DGNSS
  gnss_estimator->getNumberSatellite()
  → Solution { timestamp, status=DGNSS, pose(ENU), speed_and_bias, covariance }
```

### 3.6 NMEA Output — [src/stream/formator.cpp](src/stream/formator.cpp)

```
NmeaFormator::encode(Solution)
  encodeGGA() → $GPGGA  (lat/lon/alt, fix quality, num_sat, HDOP)
  encodeRMC() → $GPRMC  (date/time, lat/lon, speed, course)
  encodeESA() → $GPESA  (extended speed/attitude)   ← use_esa: true
  encodeESD() → $GPESD  (extended standard deviations) ← use_esd: true
  → NMEA bytes → FileStreamer → output/0428/dgnss.txt

[simultaneously]
  SolutionDataIntegration::callback(Solution)
    → est_gnss_imu_camera_srr.estimatorDataCallback(EstimatorDataCluster{solution})
```

---

## 4. SRR Pipeline (`GnssImuCameraSrrEstimator`)

Three data streams arrive independently and are jointly optimized.

### 4.1 Image Path

#### Step 1: Raw bytes → `Frame` — [src/vision/feature_handler.cpp](src/vision/feature_handler.cpp)

```
ImagePackReader::get()  → cv::Mat (640×360, grayscale)
ImageDataIntegration::dataCallback(DataCluster{cv::Mat})
  → EstimatorDataCluster{image, role=mono}
  → est_gnss_imu_camera_srr.estimatorDataCallback()

MultiSensorEstimating::handleFrontendSensors()
  → queued to image_frontend_measurements_

[Image frontend thread: runImageFrontend()]
  FeatureHandler::addImageBundle(imgs, timestamp)
    Frame::Frame(camera_model, cv::Mat, timestamp_ns, pyramid_levels)
      buildImagePyramid()            → multi-scale image
    FrameBundle::FrameBundle(frames)
    frame_bundles_.push_back(bundle)
```

#### Step 2: Feature tracking — [src/vision/feature_handler.cpp](src/vision/feature_handler.cpp)

```
FeatureHandler::processImageBundle()
  processFrame(bundle)          ← mono path (str_camera_left_roles: [mono])

    trackFeatures(frame, prev_frame)
      if IMU rotation prior available:
        use rotation prior from ImuEstimatorBase to warp search window
      Lucas-Kanade optical flow (cv::calcOpticalFlowPyrLK)
        prev keypoints → current keypoints
      for each successfully tracked feature:
        addObservation(landmark, frame, keypoint)
          landmark->obs_.push_back({frame, keypoint_idx})

    detectFeatures(frame)
      FAST detector (cell_size: 25)    → new corner keypoints
      frame.computeBearingVec(kp)     → bearing vector per keypoint
      assign new track IDs
      create new Landmark objects
      frame.addFeature(landmark, keypoint, bearing_vec)
```

#### Step 3: Keyframe selection — [src/vision/feature_handler.cpp](src/vision/feature_handler.cpp)

```
needKeyFrame(frame)
  compute disparity vs. last keyframe   ← pixel flow magnitude
  compute translation distance          ← from IMU/GNSS prior
  compute rotation angle                ← from IMU prior

  criteria (any condition triggers keyframe):
    tracked_features < kfselect_min_numkfs
    OR (not initialized): disparity > kfselect_min_disparity (15.0 px)
    OR (initialized):     angle > kfselect_min_angle (5.0°)
                          OR distance > kfselect_min_dist_metric (0.5 m)
    OR (time fallback):   dt > kfselect_min_dt (1.0 s)
                          AND disparity > kfselect_min_disparity_time_based (10.0 px)
                              ↑ guards against zero-parallax on vehicle stop
```

#### Step 4: Landmark initialization (at keyframes) — [src/vision/feature_handler.cpp](src/vision/feature_handler.cpp)

```
initializeLandmarks(keyframe)
  for each uninitialized feature observed at keyframe:
    find reference keyframe with same landmark
    check: pixel_disparity > min_disparity_init_landmark (10.0 px)
           translation     > min_translation_init_landmark (1.0 m)
           parallax_angle  > threshold
    if all pass:
      depthFromTriangulation(bearing_ref, bearing_cur, T_ref_cur)
        → depth (scalar)
      landmark->pos_ = T_world_ref * (bearing_ref * depth)   ← ENU 3D position
      feature->type_ = FeatureType::kSeed
```

#### Step 5: FrameBundle → estimator

```
EstimatorDataCluster{frame_bundle=FrameBundle, role=mono}
  → est_gnss_imu_camera_srr.measurements_.push(data)
  → backend thread picks up via runMeasurementAddin()
```

---

### 4.2 IMU Path — [src/imu/imu_estimator_base.cpp](src/imu/imu_estimator_base.cpp)

```
IMUPackReader::get()  → ImuMeasurement { timestamp, angular_velocity, linear_acceleration }
ImuDataIntegration::dataCallback()
  → EstimatorDataCluster{imu}
  → est_gnss_imu_camera_srr.estimatorDataCallback()

MultiSensorEstimating::handleTimePropagationSensors()
  estimator_->addMeasurement(EstimatorDataCluster{imu})

ImuEstimatorBase::addImuMeasurement(measurement)
  rotate to body frame:
    angular_velocity   = R_body_imu * angular_velocity   ← body_to_imu_rotation: [0,0,0]
    linear_acceleration= R_body_imu * linear_acceleration
  imu_measurements_.push_back(rotated_measurement)
  erase old measurements beyond state window
```

When a new IMU state is inserted (triggered by GNSS epoch or keyframe):

```
ImuEstimatorBase::addImuResidualBlock(last_state, cur_state)
  collect imu_measurements_ between last_state.t and cur_state.t
  ImuError(measurements, imu_params)    ← pre-integration factor
    ImuError::propagation()
      Runge-Kutta integration of:
        R_dot = R * skew(omega - bg)
        v_dot = R * (a - ba) + g
        p_dot = v
      + covariance propagation (Jacobian wrt states + noise)
  graph_->addResidualBlock(
    ImuError,
    nullptr,                            ← no loss function on IMU
    pose[last], speed_bias[last], pose[cur], speed_bias[cur]
  )
```

---

### 4.3 GNSS Solution Path — [src/fusion/gnss_imu_camera_srr_estimator.cpp](src/fusion/gnss_imu_camera_srr_estimator.cpp) + [src/gnss/gnss_loose_estimator_base.cpp](src/gnss/gnss_loose_estimator_base.cpp)

```
SolutionDataIntegration::callback(Solution from est_dgnss)
  → EstimatorDataCluster{solution, role=position_and_velocity}
  → est_gnss_imu_camera_srr.estimatorDataCallback()

GnssImuCameraSrrEstimator::addMeasurement(EstimatorDataCluster{solution})
  convertSolutionToGnssSolution(solution)
    position:   ENU → ECEF rotation
    velocity:   rotate velocity vector to ECEF
    covariance: propagate through rotation Jacobian
    → GnssSolution { timestamp, position_ECEF, velocity_ECEF, covariance, status=DGNSS }

GnssImuCameraSrrEstimator::addGnssSolutionMeasurementAndState(gnss_solution)
  curGnssSolution() = gnss_solution
  insertImuState(t)                     → new IMU pose + speed/bias parameter blocks
  curState().status = DGNSS

  addGnssPositionResidualBlock(state, gnss_solution)
    PositionError<7,3>(position_ECEF, info_matrix)
    graph_->addResidualBlock(
      PositionError,
      HuberLoss(max_position_error=10.0m),
      pose_block, gnss_extrinsics_block  ← offset [-0.125, 0.0, -0.475] m
    )

  addGnssVelocityResidualBlock(state, gnss_solution)
    VelocityError<7,9,3>(velocity_ECEF, cov, angular_velocity)
    graph_->addResidualBlock(
      VelocityError,
      HuberLoss,
      pose_block, speed_bias_block, gnss_extrinsics_block
    )

  addZUPTResidualBlock(state)           ← if near-zero IMU motion
  if car_motion and speed > 1.0 m/s:
    addHMCResidualBlock(state)          ← heading from velocity direction
    addNHCResidualBlock(state)          ← lateral velocity = 0
```

---

### 4.4 Visual Initialization — [src/fusion/gnss_imu_camera_srr_estimator.cpp](src/fusion/gnss_imu_camera_srr_estimator.cpp)

Visual initialization runs once, gated by GNSS/IMU convergence:

```
GnssImuCameraSrrEstimator::visualInitialization()
  if yaw_std > min_yaw_std_init_visual (10.0°): return  ← wait for GNSS/IMU convergence
  if sizeOfKeyframeStates() < 2: return                 ← need 2 keyframes

  for each keyframe pair:
    get IMU pose estimates T_w_i1, T_w_i2
    T_c1_c2 = T_C_B * T_w_i1^-1 * T_w_i2 * T_B_C      ← camera-to-camera transform
    feature_handler_->initializeLandmarks(keyframe)     ← triangulate at metric scale
    visual_initialized_ = true
```

---

### 4.5 Joint Optimization — [src/fusion/gnss_imu_camera_srr_estimator.cpp](src/fusion/gnss_imu_camera_srr_estimator.cpp)

Triggered each time a new keyframe or GNSS epoch arrives:

#### Graph assembly (at keyframe)

```
VisualEstimatorBase::addImageMeasurementAndState(frame_bundle)
  addKeyframeParameterBlock(bundle_id, pose_prior)

  addLandmarkParameterBlocksWithResiduals(state)
    for each landmark observed in this keyframe:
      if not in graph:
        graph_->addParameterBlock(landmark_id, HomogeneousPoint)
      for each past frame observing this landmark:
        addReprojectionErrorResidualBlock(frame_state, feature, kp_idx)
          info = (1/feature_error_std)^2
                  * 2^(-pyramid_level)
          if observations >= min_observation_stable (20):
            info = (1/stable_feature_error_std)^2   ← 1.0 px (tight)
          else:
            info = (1/feature_error_std)^2           ← 10.0 px (loose)
          ReprojectionError(bearing_vec, info_matrix)
          graph_->addResidualBlock(
            ReprojectionError,
            HuberLoss(landmark_outlier_rejection_threshold=2.0 px),
            pose_block[frame], landmark_block, cam_extrinsics_block
          )
```

#### Ceres solve

```
GnssImuCameraSrrEstimator::estimate()
  EstimatorBase::optimize()
    ceres::Solver::Options {
      solver_type:                DENSE_SCHUR
      trust_region_strategy:      DOGLEG
      max_num_iterations:         5
      max_solver_time_in_seconds: 0.02
      num_threads:                4
    }
    graph_->solve()
    updateCovariance()
```

#### Post-optimization

```
  updateLandmarks()
    for each landmark in graph:
      extract 3D position from HomogeneousPoint block
      landmark->pos_ = optimized world position        ← updates frontend map

  updateFrameStateToFrontend()
    frame->set_T_w_imu(optimized_pose)                 ← propagates pose to FeatureHandler

  rejectReprojectionErrorOutlier()
    for each reprojection residual:
      if residual > 2.0 px:
        remove landmark from graph
        mark as outlier in FeatureHandler
    if ratio_rejected > diverge_max_reject_ratio (0.5)
       AND consecutive_rejects > diverge_min_num_continuous_reject (10):
      flag visual divergence
```

#### Marginalization

```
  marginalization()
    if sizeOfKeyframeStates() > max_keyframes (10):
      frameMarginalization()
        collect Jacobians for oldest keyframe states + intermediate GNSS states + landmarks
        applyMarginalization()
          prior_error = SparsePriorError(H, b)
          graph_->addResidualBlock(prior_error, ...)   ← prior encodes marginalized info
        erase oldest keyframe state + landmarks
    gnssMarginalization()
      sparsifyGnssStates()                             ← keep max 5 GNSS states
```

---

### 4.6 Solution Output — [src/fusion/multisensor_estimating.cpp](src/fusion/multisensor_estimating.cpp)

```
MultiSensorEstimating::outputSolution()
  getPoseEstimateAt(t)          → pose (position ENU + quaternion)
  getSpeedAndBiasEstimateAt(t) → velocity, gyro bias, accel bias
  getCovarianceAt(t)           → 15×15 matrix (pos, att, vel, bg, ba)
  getSolutionStatus()          → DGNSS (inherited from latest GNSS solution)
  → Solution { timestamp, status=DGNSS, pose, speed_and_bias, covariance }

NmeaFormator::encode(Solution)
  encodeGGA() → $GPGGA
  encodeRMC() → $GPRMC
  encodeESA() → $GPESA
  encodeESD() → $GPESD
  → output/0428/dgnss_imu_camera.txt
```

---

## 5. End-to-End Data Flow Summary

```
FilesReading::run()
│
├─ RINEXReader (rover.obs) ──────────────────────────────────────────┐
├─ RINEXReader (base.obs)  ─→ RINEXFormator::decode()               │
│                              → GnssMeasurement (rover/ref)        │
│                              → DifferentialMeasurementsAlign       │
├─ RINEXReader (base.nav)  ─→ nav_t ephemeris (passed via satposs) ─┤
│                                                                    │
│  DgnssEstimator::addGnssMeasurementAndState(rov, ref)             │
│    SPP prior → DD pairs → pseudorange + Doppler residuals          │
│    Ceres optimize (DENSE_SCHUR, DOGLEG, 10 iter, 0.05 s)          │
│    FDE loop: reject satellites with residual > 4.0 m              │
│    → Solution { status=DGNSS, position, velocity, covariance }    │
│         │                                                          │
│         ├──→ NmeaFormator → output/0428/dgnss.txt                 │
│         │                                                          │
│         └──→ SolutionDataIntegration ──────────────────────┐      │
│                                                             │      │
├─ IMUPackReader ─→ ImuDataIntegration                        │      │
│                  ImuEstimatorBase::addImuMeasurement()      │      │
│                  body-frame rotation, buffer               │      │
│                                             ↓              ↓      │
├─ ImagePackReader ─→ ImageDataIntegration    GnssImuCameraSrrEstimator
│                     FeatureHandler::addImageBundle()
│                       Frame + pyramid build
│                       trackFeatures() → Lucas-Kanade OF
│                       detectFeatures() → FAST corners
│                       needKeyFrame()  → disparity/angle/time
│                       setKeyFrame() + initializeLandmarks()
│                                            ↓
│                     ImuEstimatorBase::addImuResidualBlock()
│                       ImuError (pre-integration, Runge-Kutta)
│                                            ↓
│                     addGnssPositionResidualBlock() ← PositionError
│                     addGnssVelocityResidualBlock() ← VelocityError
│                     addHMCResidualBlock() + addNHCResidualBlock()
│                                            ↓
│                     addLandmarkParameterBlocksWithResiduals()
│                       ReprojectionError per observation
│                       (10 px loose → 1 px stable after 20 obs)
│                                            ↓
│                     Ceres optimize (DENSE_SCHUR, DOGLEG, 5 iter, 0.02 s)
│                     rejectReprojectionErrorOutlier() > 2.0 px
│                     updateLandmarks() + updateFrameStateToFrontend()
│                     marginalization() at max_keyframes=10
│                                            ↓
│                     → Solution { status=DGNSS, pose(ENU+quat),
│                                  velocity, covariance(15×15) }
│                                            ↓
└────────────────────── NmeaFormator → output/0428/dgnss_imu_camera.txt
```

---

## 6. Key Class–File Index

| Class | File |
|-------|------|
| `NodeOptionHandle` | [src/utility/node_option_handle.cpp](src/utility/node_option_handle.cpp) |
| `NodeHandle` | [src/stream/node_handle.cpp](src/stream/node_handle.cpp) |
| `FilesReading` | [src/stream/files_reading.cpp](src/stream/files_reading.cpp) |
| `MultiSensorSingleThreadEstimating` | [src/fusion/multisensor_estimating.cpp](src/fusion/multisensor_estimating.cpp) |
| `DgnssEstimator` | [src/gnss/dgnss_estimator.cpp](src/gnss/dgnss_estimator.cpp) |
| `GnssImuCameraSrrEstimator` | [src/fusion/gnss_imu_camera_srr_estimator.cpp](src/fusion/gnss_imu_camera_srr_estimator.cpp) |
| `GnssEstimatorBase` | [src/gnss/gnss_estimator_base.cpp](src/gnss/gnss_estimator_base.cpp) |
| `GnssLooseEstimatorBase` | [src/gnss/gnss_loose_estimator_base.cpp](src/gnss/gnss_loose_estimator_base.cpp) |
| `ImuEstimatorBase` | [src/imu/imu_estimator_base.cpp](src/imu/imu_estimator_base.cpp) |
| `VisualEstimatorBase` | [src/vision/visual_estimator_base.cpp](src/vision/visual_estimator_base.cpp) |
| `FeatureHandler` | [src/vision/feature_handler.cpp](src/vision/feature_handler.cpp) |
| `EstimatorBase` | [src/estimate/estimator_base.cpp](src/estimate/estimator_base.cpp) |
| `RINEXFormator` | [src/stream/formator.cpp](src/stream/formator.cpp) |
| `NmeaFormator` | [src/stream/formator.cpp](src/stream/formator.cpp) |
| `GnssDataIntegration` | [src/stream/data_integration.cpp](src/stream/data_integration.cpp) |

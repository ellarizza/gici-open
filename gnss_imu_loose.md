# Codebase Execution Map: `post_DGNSS_LC_epson_imu.yaml`

This document traces every function executed when GICI runs with `option/mini_car/post_DGNSS_LC_epson_imu.yaml`. The config defines two chained estimators: a standalone DGNSS estimator whose output feeds a GNSS/IMU loose-coupling (LC) estimator.

---

## Pipeline Overview

```
/data/0428/rover.obs  ──┐
/data/0428/base.obs   ──┤─► DgnssEstimator ──► dgnss.txt (NMEA)
/data/0428/base.nav   ──┘        │
                                  └─► GnssImuLcEstimator ──► dgnss_imu.txt (NMEA)
/data/0428/imu.bin   ────────────────────►
```

**Thread count (post-file replay mode):** 1 FilesReading + 2 SingleThread estimating + 2 output Streaming = ~5 threads.

---

## 1. Entry Point

### `main()` — `src/gici_main.cpp:18`

**Signature:** `int main(int argc, char** argv)`

| Step | Code Location | Action |
|------|--------------|--------|
| 1 | L20–33 | Load YAML config from `argv[1]` via `YAML::LoadFile()` |
| 2 | L35–51 | Initialize Google Logging (`glog`): `min_log_level=0`, `log_to_stderr=false`, output to `/workspace/logs/` |
| 3 | L54 | `initializeSignalHandles()` — install SIGSEGV/SIGABRT handlers |
| 4 | L57–62 | Construct `NodeOptionHandle(yaml)` — validates and organizes all nodes |
| 5 | L65–66 | Construct `NodeHandle(node_option_handle)` — instantiates threads and binds data pipelines |
| 6 | L69–77 | Log counts: 6 streamers, 2 formators, 2 estimators |
| 7 | L80 | `SpinControl::run()` — launches all threads |
| 8 | L83–86 | Main thread sleeps in 100ms loop until SIGINT |

**Output:** 0 (success) or -1 (YAML parse error)

---

## 2. Configuration Parsing

### `NodeOptionHandle::NodeOptionHandle()` — `src/utility/node_option_handle.cpp:15`

**Signature:** `NodeOptionHandle::NodeOptionHandle(const YAML::Node& yaml_node)`

Validates all nodes and builds their bidirectional connection graph.

#### Inner node types constructed:

| Class | Prefix | Fields |
|-------|--------|--------|
| `StreamerNodeBase` | `str_` | `tag`, `type`, `input_tags`, `output_tags`, `this_node` |
| `FormatorNodeBase` | `fmt_` | + `io` (input/output/log) |
| `EstimatorNodeBase` | `est_` | + `input_tag_roles` (maps each input tag to its role) |

#### Nodes created from the YAML:

| Tag | Kind | Type | Path / Role |
|-----|------|------|-------------|
| `str_gnss_rov` | Streamer | post-file | `/data/0428/rover.obs` |
| `str_gnss_ref` | Streamer | post-file | `/data/0428/base.obs` |
| `str_gnss_eph` | Streamer | post-file | `/data/0428/base.nav` |
| `str_imu` | Streamer | post-file | `/data/0428/imu.bin` |
| `str_dgnss_solution_file` | Streamer | file output | `/workspace/output/0428/dgnss.txt` |
| `str_dgnss_lc_solution_file` | Streamer | file output | `/workspace/output/0428/dgnss_imu.txt` |
| `fmt_dgnss_solution_file` | Formator | nmea (output) | — |
| `fmt_dgnss_lc_solution_file` | Formator | nmea (output) | — |
| `est_dgnss` | Estimator | dgnss | inputs: rov(rover), ref(reference), eph(ephemeris) |
| `est_gnss_imu_lc` | Estimator | gnss_imu_lc | inputs: imu(major), est_dgnss(position_and_velocity) |

#### Connection graph built:
```
str_gnss_rov ──────────────────────────────────► est_dgnss
str_gnss_ref ──────────────────────────────────► est_dgnss
str_gnss_eph ──────────────────────────────────► est_dgnss
                                                    │
str_imu ───────────────────────────────────────► est_gnss_imu_lc
                                                    ▲
est_dgnss ─────────────────────────────────────────┘
           └──► fmt_dgnss_solution_file ──► str_dgnss_solution_file

est_gnss_imu_lc ──► fmt_dgnss_lc_solution_file ──► str_dgnss_lc_solution_file
```

---

## 3. Node Initialization

### `NodeHandle::NodeHandle()` — `src/stream/node_handle.cpp:16`

**Signature:** `NodeHandle::NodeHandle(const NodeOptionHandlePtr& nodes)`

| Step | Action |
|------|--------|
| 1 | Skips post-file streamers for `Streaming` construction (they go to `FilesReading`) |
| 2 | Creates 2 `Streaming` objects for the output file streamers |
| 3 | Creates 1 `FilesReading` object covering the 4 post-file streamers |
| 4 | For each estimator: detects post-file mode → creates `MultiSensorSingleThreadEstimating` (not the 3-thread variant) |
| 5 | `bindPostFileToEstimator()`: wires FilesReading callbacks into each estimator's `DataIntegration` |
| 6 | `bindEstimatorToFormatorToStreamer()`: wires each estimator's solution output to its formator then to the file Streaming |
| 7 | `bindEstimatorToEstimator()`: wires `est_dgnss` solution output into `est_gnss_imu_lc` input |

#### Type string → estimator class (from `src/utility/option.cpp`):

| YAML `type` | `EstimatorType` enum | Concrete class |
|-------------|---------------------|----------------|
| `"dgnss"` | `EstimatorType::Dgnss` | `DgnssEstimator` |
| `"gnss_imu_lc"` | `EstimatorType::GnssImuLc` | `GnssImuLcEstimator` |

---

## 4. Thread Model

### `SpinControl::run()` starts all threads:

| Thread | Class | Rate | Role |
|--------|-------|------|------|
| FilesReading | `FilesReading` | replay speed × real-time | Reads post-file data, synchronizes timestamps, dispatches to estimators |
| Estimator-0 | `MultiSensorSingleThreadEstimating` | driven by data arrival | Runs `DgnssEstimator` |
| Estimator-1 | `MultiSensorSingleThreadEstimating` | driven by data arrival | Runs `GnssImuLcEstimator` |
| Output-0 | `Streaming` | 5ms loop | Writes `dgnss.txt` |
| Output-1 | `Streaming` | 5ms loop | Writes `dgnss_imu.txt` |

> **Note:** Post-file mode uses `MultiSensorSingleThreadEstimating` (single-threaded). Real-time mode would use `MultiSensorEstimating` which spawns 3 sub-threads per estimator: image frontend (1 kHz), measurement addin (1 kHz), and backend optimizer (1 kHz).

---

## 5. FilesReading Thread

### `FilesReading::run()` — `src/stream/files_reading.cpp`

**Signature:** `void FilesReading::run()`

**Loop (each epoch):**

| Step | Action | Output |
|------|--------|--------|
| 1 | `streamer_->read(buf_, buf_size_)` for each post-file streamer | Raw bytes from RINEX/IMU binary |
| 2 | Call `formator->decode(buf, size, data_cluster_vec)` (RINEX or imu-pack decoder) | `std::vector<EstimatorDataCluster>` |
| 3 | Synchronize across all streams by timestamp | Aligned epoch |
| 4 | For each data cluster: call registered `DataIntegration` callback | Routes to correct estimator input |

**Data formats decoded:**
- `gnss-rinex` → `GnssMeasurement` (observations, code/carrier phase per satellite per frequency)
- `imu-pack` → `ImuMeasurement` (timestamp, accel xyz, gyro xyz at 200 Hz)

---

## 6. DataIntegration Routing

### `GnssDataIntegration::addMeasurement()` / `ImuDataIntegration::addMeasurement()`

These objects sit between FilesReading and each estimator. They check the `role` field of each incoming data to decide which estimator input slot it belongs to.

| Source tag | Role | Reaches |
|------------|------|---------|
| `str_gnss_rov` | `rover` | `est_dgnss` GNSS rover slot |
| `str_gnss_ref` | `reference` | `est_dgnss` GNSS reference slot |
| `str_gnss_eph` | `ephemeris` | `est_dgnss` GNSS ephemeris slot |
| `str_imu` | `major` | `est_gnss_imu_lc` IMU slot |
| `est_dgnss` (solution) | `position_and_velocity` | `est_gnss_imu_lc` solution slot |

Each call ultimately invokes `MultiSensorEstimating::estimatorDataCallback()`.

---

## 7. MultiSensor Estimating (Single Thread)

### `MultiSensorSingleThreadEstimating` — `src/fusion/multisensor_single_thread_estimating.cpp`

In post-file mode this is the simpler variant. It processes one measurement at a time in the order they arrive from FilesReading.

### `MultiSensorEstimating::estimatorDataCallback()` — `src/fusion/multisensor_estimating.cpp:494`

**Signature:** `void estimatorDataCallback(const EstimatorDataCluster& data)`

- Input: `EstimatorDataCluster` (one populated sensor measurement)
- Action: Push to `measurement_addin_buffer_` (mutex-protected deque)

### `MultiSensorEstimating::putMeasurements()` — `src/fusion/multisensor_estimating.cpp:757`

**Signature:** `void putMeasurements()`

Transfers from addin buffer to the processing queue with time alignment:

| Measurement type | Handler |
|-----------------|---------|
| IMU | `handleTimePropagationSensors()` → directly to estimator (high frequency) |
| Camera | `handleFrontendSensors()` → image frontend thread |
| GNSS reference | Direct to `measurements_` queue |
| GNSS solution (from another estimator) | `handleNonTimePropagationSensors()` → time-aligned push to `measurements_` |

### `MultiSensorEstimating::processEstimator()` — `src/fusion/multisensor_estimating.cpp:789`

**Signature:** `void processEstimator()`

Main estimation loop:

| Step | Action |
|------|--------|
| 1 | Pop front measurement from `measurements_` deque |
| 2 | On first GNSS measurement: call `setCoordinate()` to anchor ENU origin |
| 3 | Call `estimator_->addMeasurement(measurement)` |
| 4 | If `addMeasurement` returns true: call `estimator_->estimate()` |
| 5 | Check divergence flag; if diverged: call `resetProcessors()` |
| 6 | Push timestamp to `output_timestamps_` for solution retrieval |

---

## 8. Estimator Base

### `EstimatorBase` — `src/estimate/estimator_base.cpp`

Shared base for all concrete estimators. Owns the Ceres graph and state deque.

#### Key members:
| Member | Type | Purpose |
|--------|------|---------|
| `graph_` | `std::shared_ptr<Graph>` | Ceres problem wrapper |
| `states_` | `std::deque<State>` | Sliding window of poses |
| `status_` | `EstimatorStatus` | Initializing / Running / Diverged |
| `marginalization_error_` | `MarginalizationError*` | Accumulated prior from marginalized states |
| `covariances_` | `map<timestamp, Matrix15d>` | Per-epoch covariance matrices |

#### Key methods:

### `EstimatorBase::optimize()` — `L30`
**Signature:** `void optimize()`
- Configures Ceres `Solver::Options` from `base_options_` (solver type, threads, max iterations, time limit)
- Calls `graph_->solve()`
- If `compute_covariance`: calls `updateCovariance()`

### `EstimatorBase::getPoseEstimateAt()` — `L127`
**Signature:** `bool getPoseEstimateAt(double timestamp, Transformation& T_WS)`
- Searches `states_` deque for matching timestamp
- Calls `getPoseEstimate(state)` → extracts position + quaternion from parameter block
- **Output:** `T_WS` (pose in world/ENU frame), returns false if not found

### `EstimatorBase::getSpeedAndBiasEstimateAt()` — `L150`
**Signature:** `bool getSpeedAndBiasEstimateAt(double timestamp, SpeedAndBias& speed_and_bias)`
- Same pattern as `getPoseEstimateAt` but returns 9-vector: velocity (3) + gyro bias (3) + accel bias (3)

### `EstimatorBase::applyMarginalization()` — `L74`
**Signature:** `void applyMarginalization()`
- Collects all residuals touching the oldest state's parameter blocks
- Calls `marginalization_error_->marginalizeOut()` to produce a prior
- Adds the prior as a new residual block in the graph (replaces marginalized states)

---

## 9. Graph

### `Graph` — `src/estimate/graph.cpp` / `include/gici/estimate/graph.h`

Thin wrapper over `ceres::Problem`. All parameter blocks and residual blocks are keyed by `BackendId`.

| Method | Signature | Action |
|--------|-----------|--------|
| `addParameterBlock()` | `void(BackendId id, int dim, int local_dim, ParamType)` | Registers a parameter vector with Ceres |
| `addResidualBlock()` | `ceres::ResidualBlockId(ErrorInterface*, LossFunction*, vector<BackendId> params)` | Adds a cost function connecting listed params |
| `removeResidualBlock()` | `bool(ceres::ResidualBlockId)` | Removes a residual (used before marginalization) |
| `removeParameterBlock()` | `void(BackendId)` | Removes a parameter block |
| `solve()` | `void()` | Runs `ceres::Solve(options, &problem_, &summary_)` |
| `residuals()` | `ResidualBlockCollection(BackendId)` | Returns all residual blocks touching a parameter |
| `parameterBlockExists()` | `bool(BackendId)` | Checks if parameter is registered |

---

## 10. DGNSS Estimator

### `DgnssEstimator` — `src/gnss/dgnss_estimator.cpp`

**Inherits:** `GnssEstimatorBase → EstimatorBase`

**Constructor parameters (from YAML):**
```yaml
dgnss_options:       { estimate_velocity: true, use_dual_frequency: true }
gnss_estimator_base_options:
  gnss_common:       { min_elevation: 12.0, min_SNR: [35.0, 30.0] }
  use_outlier_rejection: true
  max_pesudorange_error: 4.0
estimator_base_options:
  max_iteration: 10, num_threads: 2, max_solver_time: 0.05
  solver_type: dense_schur, trust_region_strategy_type: dogleg
```

### `DgnssEstimator::addMeasurement()` — `L40`

**Signature:** `bool addMeasurement(const EstimatorDataCluster& measurement)`

| Step | Action |
|------|--------|
| 1 | Route measurement to `DifferentialMeasurementsAlign` buffer by role (rover / reference / ephemeris) |
| 2 | Check if a synchronized rover+reference pair is available |
| 3 | If yes: call `addGnssMeasurementAndState(rov_meas, ref_meas)` |
| 4 | Return true if a pair was processed |

**Input:** `EstimatorDataCluster` with `gnss` field populated, role = rover/reference/ephemeris
**Output:** `bool` — true when a rover+reference pair was successfully added to the graph

### `DgnssEstimator::addGnssMeasurementAndState()` — `L52`

**Signature:** `bool addGnssMeasurementAndState(const GnssMeasurement& rov, const GnssMeasurement& ref)`

| Step | Action | Graph effect |
|------|--------|-------------|
| 1 | Call `SppEstimator::addMeasurement(rov)` + `estimate()` | Get initial position for linearization |
| 2 | `gnss_common::formPseudorangeDDPair(rov, ref, eph)` | Build double-difference observation pairs |
| 3 | `graph_->addParameterBlock(position_id, 3)` | Add 3D position block |
| 4 | If `estimate_velocity`: `graph_->addParameterBlock(velocity_id, 3)` + frequency block | |
| 5 | For each DD pair: `graph_->addResidualBlock(PseudorangeDDError, ...)` | Add pseudorange residual |
| 6 | For each satellite: `graph_->addResidualBlock(DopplerError, ...)` | Add Doppler residual |
| 7 | Remove parameter blocks from states older than window size 2 | |

**Output:** `bool` — false if < 4 satellites visible

### `DgnssEstimator::estimate()` — `L127`

**Signature:** `bool estimate()`

| Step | Action |
|------|--------|
| 1 | Loop: call `optimize()`, then `rejectPseudorangeOutlier()` |
| 2 | Repeat until no outlier is rejected (`use_outlier_rejection: true`) |
| 3 | Set `solution_status_ = GnssSolutionStatus::DGNSS` |
| 4 | Log final cost and iteration count |
| 5 | `shiftMemory()`: slide window forward |

**Output:** `Solution` position + velocity now available in graph parameter blocks

---

## 11. GNSS/IMU Initializer

### `GnssImuInitializer` — `src/fusion/gnss_imu_initializer.cpp`

**Inherits:** `GnssLooseEstimatorBase`, `ImuEstimatorBase`, `EstimatorBase` (virtual multiple inheritance)

This object runs only until the estimator is initialized, then hands off its states to `GnssImuLcEstimator`.

**Constructor parameters (from YAML):**
```yaml
gnss_imu_initializer_options:
  max_iteration: 30, num_threads: 4, max_solver_time: 0.5
  gnss_extrinsics: [-0.125, 0.0, -0.475]   # GNSS antenna offset from IMU body (m)
  gnss_extrinsics_initial_std: [0.05, 0.05, 0.05]
  time_window_length_slow_motion: 1.0        # seconds of static data for attitude init
  time_window_length_dynamic_motion: 2.0     # seconds of dynamic data for velocity init
  min_acceleration: 0.02                     # m/s² threshold for dynamic phase
```

### `GnssImuInitializer::addMeasurement()` — `L44`

**Signature:** `bool addMeasurement(const EstimatorDataCluster& measurement)`

| Branch | Condition | Action |
|--------|-----------|--------|
| IMU | `measurement.imu != nullptr` | Call `addImuMeasurement()` (preintegration accumulation) |
| Solution | `measurement.solution != nullptr` | Call `addGnssSolutionMeasurement()` |

### `GnssImuInitializer::addGnssSolutionMeasurement()` — `L96`

**Signature:** `bool addGnssSolutionMeasurement(const GnssSolution& solution)`

Runs two initialization phases:

**Phase 1 — Slow Motion (static):** calls `slowMotionInitialization()`

| Step | Action | Output |
|------|--------|--------|
| 1 | Collect IMU measurements over `time_window_length_slow_motion` (1.0 s) | |
| 2 | `initPoseAndBiases()`: compute gravity direction → initial pitch, roll | `initial_rotation_` |
| 3 | Average gyro readings → initial gyro bias | `initial_gyro_bias_` |
| 4 | Set `zero_motion_finished_ = true` | |

**Phase 2 — Dynamic Motion:** once `zero_motion_finished_`

| Step | Action | Output |
|------|--------|--------|
| 1 | Accumulate DGNSS solutions and IMU over `time_window_length_dynamic_motion` (2.0 s) | |
| 2 | Compute initial velocity from DGNSS position differences | `initial_velocity_` |
| 3 | Check `∥acceleration∥ > min_acceleration` (0.02 m/s²) to confirm dynamic motion | |
| 4 | If `car_motion=true`: compute initial yaw from velocity direction | `initial_yaw_` |
| 5 | `putMeasurementAndStateToGraph()`: add all IMU states + GNSS residuals to graph | |

### `GnssImuInitializer::estimate()` — `L234`

**Signature:** `bool estimate()`
- Calls `optimize()` on the accumulated initialization graph
- Sets `finished_ = true`
- **Output:** optimized initial pose, velocity, gyro/accel biases

### `GnssImuInitializer::arrangeToEstimator()` — `L252`

**Signature:** `bool arrangeToEstimator(int window_length, MarginalizationError*, deque<State>&, ...)`
- If `states_.size() > window_length (3)`: marginalizes oldest states into a prior
- Returns the trimmed state deque and marginalization data ready for the main estimator

---

## 12. GNSS/IMU Loose-Coupling Estimator

### `GnssImuLcEstimator` — `src/fusion/gnss_imu_lc_estimator.cpp`

**Inherits:** `GnssLooseEstimatorBase`, `ImuEstimatorBase`, `EstimatorBase` (virtual multiple inheritance)

**Constructor parameters (from YAML):**
```yaml
gnss_imu_lc_options:   { max_window_length: 3 }
gnss_loose_estimator_base_options:   { max_position_error: 30.0 }
imu_estimator_base_options:
  imu_parameters:
    a_max: 98.065, g_max: 7.854
    sigma_bg: 0.1,  sigma_ba: 5
    sigma_g_c: 4.538e-05, sigma_a_c: 0.0011768
    sigma_gw_c: 4.2e-5,   sigma_aw_c: 1.4e-4
    rate: 200
  car_motion: true
  body_to_imu_rotation: [180.0, 0.0, 90.0]   # Epson IMU mounting rotation
  car_motion_min_velocity: 0.05
  car_motion_max_anguler_velocity: 0.1
  use_zupt: true
  zupt_duration: 0.5
  zupt_sigma_zero_velocity: 0.2
estimator_base_options:
  max_iteration: 5, num_threads: 4, max_solver_time: 0.05
  solver_type: dense_schur, trust_region_strategy_type: dogleg
  log_intermediate_data: true
  log_intermediate_data_directory: /workspace/logs/intermediate/
```

### `GnssImuLcEstimator::addMeasurement()` — `L40`

**Signature:** `bool addMeasurement(const EstimatorDataCluster& measurement)`

**Input:** `EstimatorDataCluster` containing either an `ImuMeasurement` or a `Solution` from `est_dgnss`

| Branch | Condition | Action | Returns |
|--------|-----------|--------|---------|
| Not initialized | `!initializer_->isFinished()` | Feed to initializer; if done call `setInitializationResult()` | `false` |
| IMU (role Major) | `measurement.imu != nullptr` | `addImuMeasurement()` | `false` (triggers estimate only on GNSS) |
| Solution (position_and_velocity) | `measurement.solution != nullptr` | `addGnssSolutionMeasurementAndState()` | `true` |

### `GnssImuLcEstimator::addImuMeasurement()` — (in `ImuEstimatorBase`)

**Signature:** `void addImuMeasurement(const ImuMeasurement& imu)`

- Appends raw IMU sample (timestamp, accel_xyz, gyro_xyz) to `imu_measurements_` buffer
- No graph modification yet — IMU is integrated lazily when the next GNSS epoch triggers `insertImuState()`

### `GnssImuLcEstimator::addGnssSolutionMeasurementAndState()` — `L76`

**Signature:** `bool addGnssSolutionMeasurementAndState(const GnssSolution& solution)`

| Step | Action | Graph effect |
|------|--------|-------------|
| 1 | Store solution timestamp and status | |
| 2 | Create `BackendId` for this epoch (GNSS pose type) | |
| 3 | `insertImuState(timestamp)`: | |
| | a. Integrate IMU samples from last state to this timestamp (preintegration) | Adds pose block + speed/bias block |
| | b. `graph_->addResidualBlock(ImuError, ...)` | IMU preintegration residual connecting consecutive poses |
| 4 | `graph_->addResidualBlock(GnssPositionError, solution.position, covariance)` | GNSS position constraint |
| 5 | `graph_->addResidualBlock(GnssVelocityError, solution.velocity, covariance)` | GNSS velocity constraint |
| 6 | If `use_zupt` and velocity near zero: `graph_->addResidualBlock(ZuptError, ...)` | Zero-velocity update |
| 7 | If `car_motion`: `graph_->addResidualBlock(HmcError, ...)` | Heading measurement constraint |
| 8 | If `car_motion`: `graph_->addResidualBlock(NhcError, ...)` | Non-holonomic constraint (lateral/vertical velocity = 0) |

**Output:** `true` — signals caller to invoke `estimate()`

### `GnssImuLcEstimator::estimate()` — `L113`

**Signature:** `bool estimate()`

| Step | Action |
|------|--------|
| 1 | Loop: `optimize()`, then `rejectGnssPositionAndVelocityOutliers()` |
| 2 | Repeat until no outlier is rejected |
| 3 | Track consecutive GNSS rejection count; if > threshold → diverge |
| 4 | If `states_.size() >= max_window_length (3)`: call `marginalization()` |
| 5 | `shiftMemory()` |

### `GnssImuLcEstimator::marginalization()` — `L190`

**Signature:** `void marginalization()`

| Step | Action |
|------|--------|
| 1 | `eraseOldMarginalization()` — remove previous prior residual from graph |
| 2 | `addImuStateMarginBlockWithResiduals()` — collect oldest IMU state + all touching residuals |
| 3 | `applyMarginalization()` — compute Schur complement, add as new prior residual |

### `GnssImuLcEstimator::setInitializationResult()` — `L160`

**Signature:** `void setInitializationResult(const GnssImuInitializer& initializer)`

- Calls `initializer.arrangeToEstimator()` to get trimmed states and marginalization prior
- Copies states into `states_`, sets `gnss_extrinsics_id_`
- Sets `can_compute_covariance_ = true`

---

## 13. Solution Output Chain

### `MultiSensorEstimating::updateSolution()` — `L544`

**Signature:** `bool updateSolution()`

Called after each successful `estimate()`:

| Step | Call | Output field populated |
|------|------|----------------------|
| 1 | `estimator_->getPoseEstimateAt(ts, T_WS)` | `solution_.pose` |
| 2 | `estimator_->getSpeedAndBiasEstimateAt(ts, sb)` | `solution_.speed_and_bias` |
| 3 | `GnssLooseEstimatorBase::getSolutionStatus()` | `solution_.status` (DGNSS) |
| 4 | `estimator_->getCovarianceAt(ts, cov)` | `solution_.covariance` (15×15) |

### `EstimatingBase::outputSolution()` — `src/estimate/estimating.cpp`

**Signature:** `void outputSolution(const Solution& solution)`

- For each registered output callback: calls `output_data_callbacks_[i](solution)`
- **For `est_dgnss`:** callback is `Streaming::outputDataCallback` on the `fmt_dgnss_solution_file` Streaming
- **For `est_gnss_imu_lc`:** callback is `Streaming::outputDataCallback` on the `fmt_dgnss_lc_solution_file` Streaming

### `NmeaFormator::encode()` — `src/stream/formator.cpp`

**Signature:** `int encode(const Solution& solution, uint8_t* buf, int max_size)`

Serializes `Solution` into NMEA sentences:
- `$GPGGA` / `$GNRMC` — position, quality, time
- `$PESA` (ESA) — attitude/speed extension
- `$PESD` (ESD) — covariance extension

### `Streaming::run()` (output mode) — `src/stream/streaming.cpp`

Checks `need_output_` flag every 5ms. When true:
- `streamer_->write(buf_output_, buf_size_output_)` — writes NMEA bytes to file
- Resets `need_output_ = false`

---

## 14. Key Data Structures

### `EstimatorDataCluster`
Discriminated union of sensor measurements dispatched through the pipeline:

```cpp
struct EstimatorDataCluster {
  double timestamp;
  std::string tag;            // source streamer/estimator tag
  GnssMeasurement* gnss;      // raw GNSS observations (rover/ref/eph)
  GnssRole gnss_role;
  ImuMeasurement* imu;        // accel + gyro sample
  ImuRole imu_role;
  Solution* solution;         // solution from upstream estimator
  SolutionRole solution_role; // position_and_velocity
  cv::Mat* image;             // (unused in this config)
};
```

### `GnssSolution`
Internal solution type passed from `DgnssEstimator` to `GnssImuLcEstimator`:

```cpp
struct GnssSolution {
  double timestamp;
  Eigen::Vector3d position;   // ECEF (m)
  Eigen::Vector3d velocity;   // ECEF (m/s)
  bool has_velocity;
  GnssSolutionStatus status;  // DGNSS
  Eigen::Matrix<double,6,6> covariance; // position + velocity
};
```

### `Solution`
Output struct written to NMEA:

```cpp
struct Solution {
  double timestamp;
  GeoCoordinatePtr coordinate; // ENU origin (first GNSS fix)
  Transformation pose;         // position (ENU, m) + quaternion
  SpeedAndBias speed_and_bias; // velocity (m/s), gyro bias, accel bias
  Eigen::Matrix<double,15,15> covariance;
  GnssSolutionStatus status;
  int num_satellites;
  double differential_age;
};
```

### `State` (sliding-window node)
```cpp
struct State {
  double timestamp;
  BackendId id;           // BackendId encoding type + epoch
  BackendId id_in_graph;  // actual parameter block ID in Ceres
  GnssSolutionStatus status;
};
```

---

## 15. Full Call Chain Summary

### DGNSS Estimator Path (per GNSS epoch, ~1 Hz)

```
FilesReading::run()
 └─ formator->decode(buf)                         → GnssMeasurement (rover/ref/eph)
    └─ DataIntegration callback
       └─ MultiSensorEstimating::estimatorDataCallback()
          └─ push to measurement_addin_buffer_

MultiSensorEstimating::processEstimator()
 └─ DgnssEstimator::addMeasurement()
    └─ DifferentialMeasurementsAlign::add(rov/ref/eph)
       └─ [when rover+ref pair ready]
          └─ DgnssEstimator::addGnssMeasurementAndState(rov, ref)
             ├─ SppEstimator::addMeasurement() + estimate()    → initial position prior
             ├─ gnss_common::formPseudorangeDDPair()           → DD observation list
             ├─ graph_->addParameterBlock(position_id, 3)
             ├─ graph_->addParameterBlock(velocity_id, 3)
             ├─ graph_->addResidualBlock(PseudorangeDDError)   × N satellites
             └─ graph_->addResidualBlock(DopplerError)         × N satellites
 └─ [addMeasurement returns true]
    └─ DgnssEstimator::estimate()
       └─ loop:
          ├─ EstimatorBase::optimize()
          │  └─ graph_->solve()                               → Ceres minimizes cost
          └─ rejectPseudorangeOutlier()                       → remove bad DD pairs
       └─ set solution_status_ = DGNSS
       └─ shiftMemory()

MultiSensorEstimating::updateSolution()
 └─ getPoseEstimateAt()
 └─ getSpeedAndBiasEstimateAt()
 └─ getSolutionStatus()
 └─ getCovarianceAt()
 └─ output_data_callbacks_[0](solution)
    └─ NmeaFormator::encode()                                → NMEA sentences in buffer
       └─ Streaming::write() → /workspace/output/0428/dgnss.txt
```

### GNSS/IMU LC Estimator Path

**Initialization phase (first ~3 s):**

```
FilesReading::run()
 └─ [IMU at 200 Hz] → GnssImuLcEstimator::addMeasurement()
    └─ GnssImuInitializer::addMeasurement()
       └─ addImuMeasurement()                                → accumulate in imu_measurements_
 └─ [DGNSS solution ~1 Hz] → GnssImuLcEstimator::addMeasurement()
    └─ GnssImuInitializer::addMeasurement()
       └─ addGnssSolutionMeasurement()
          ├─ slowMotionInitialization()                      → pitch, roll, gyro bias (static 1 s)
          └─ [after static phase] putMeasurementAndStateToGraph()
             ├─ insertImuState() × N                        → pose + speed/bias blocks
             ├─ graph_->addResidualBlock(ImuError)          × N-1
             └─ graph_->addResidualBlock(GnssPositionError) × N
       └─ GnssImuInitializer::estimate()
          └─ optimize()                                      → initial pose/vel/biases
       └─ GnssImuLcEstimator::setInitializationResult()
          └─ arrangeToEstimator()                           → trim to window=3, marginalize older states
```

**Main estimation phase (after initialization, per GNSS epoch):**

```
[IMU at 200 Hz]:
 GnssImuLcEstimator::addMeasurement()
  └─ addImuMeasurement()                                    → append to imu_measurements_

[DGNSS solution ~1 Hz]:
 GnssImuLcEstimator::addMeasurement()
  └─ addGnssSolutionMeasurementAndState()
     ├─ insertImuState(timestamp)
     │  └─ preintegrate IMU from last state → this timestamp
     │  └─ graph_->addParameterBlock(pose_id, 7)           → new pose block
     │  └─ graph_->addParameterBlock(sb_id, 9)             → new speed/bias block
     │  └─ graph_->addResidualBlock(ImuError)              → connects to previous state
     ├─ graph_->addResidualBlock(GnssPositionError)        → DGNSS position (covariance-weighted)
     ├─ graph_->addResidualBlock(GnssVelocityError)        → DGNSS velocity
     ├─ graph_->addResidualBlock(ZuptError)                → [if stopped]
     ├─ graph_->addResidualBlock(HmcError)                 → [car_motion heading]
     └─ graph_->addResidualBlock(NhcError)                 → [car_motion lateral/vertical=0]

GnssImuLcEstimator::estimate()
 └─ loop:
    ├─ EstimatorBase::optimize()
    │  └─ graph_->solve()                                  → Ceres: joint IMU+GNSS optimization
    └─ rejectGnssPositionAndVelocityOutliers()
 └─ [if states_.size() >= 3]
    └─ marginalization()
       ├─ eraseOldMarginalization()                        → remove previous prior residual
       ├─ collect oldest state's residuals
       └─ applyMarginalization()                           → Schur complement prior

MultiSensorEstimating::updateSolution()
 └─ getPoseEstimateAt() + getSpeedAndBiasEstimateAt()
 └─ output_data_callbacks_[0](solution)
    └─ NmeaFormator::encode()
       └─ Streaming::write() → /workspace/output/0428/dgnss_imu.txt
```

---

## 16. File Index

| File | Role |
|------|------|
| [src/gici_main.cpp](src/gici_main.cpp) | Entry point |
| [src/utility/node_option_handle.cpp](src/utility/node_option_handle.cpp) | YAML parsing, node validation |
| [src/utility/option.cpp](src/utility/option.cpp) | Type string → enum conversions |
| [src/stream/node_handle.cpp](src/stream/node_handle.cpp) | Thread instantiation, pipeline binding |
| [src/stream/files_reading.cpp](src/stream/files_reading.cpp) | Post-file replay, timestamp sync |
| [src/stream/streaming.cpp](src/stream/streaming.cpp) | Real-time I/O, output file writing |
| [src/estimate/estimator_base.cpp](src/estimate/estimator_base.cpp) | Ceres graph, marginalization, covariance |
| [src/estimate/graph.cpp](src/estimate/graph.cpp) | Ceres problem wrapper |
| [src/fusion/multisensor_estimating.cpp](src/fusion/multisensor_estimating.cpp) | Thread orchestration, measurement routing |
| [src/gnss/dgnss_estimator.cpp](src/gnss/dgnss_estimator.cpp) | DD pseudorange estimator |
| [src/fusion/gnss_imu_lc_estimator.cpp](src/fusion/gnss_imu_lc_estimator.cpp) | GNSS/IMU loose-coupling estimator |
| [src/fusion/gnss_imu_initializer.cpp](src/fusion/gnss_imu_initializer.cpp) | Static + dynamic initialization |
| [include/gici/estimate/backend_id.h](include/gici/estimate/backend_id.h) | 64-bit parameter ID encoding |
| [include/gici/fusion/gnss_imu_lc_estimator.h](include/gici/fusion/gnss_imu_lc_estimator.h) | LC estimator interface |

# GNSS/IMU Loose Coupling — Code Review Notes

## 1. `burst_load` in `FileReaderBase` (`src/stream/file_reader.cpp:121`)

**Q:** What is the function of `burst_load`?

`burst_load` controls whether timestamps are assigned to decoded data or all set to `0.0`.

- **Normal mode (`burst_load: false`):** Each decoded measurement gets its actual sensor timestamp (GPS→UTC). Used for time-ordered data like GNSS observations and IMU.
- **Burst mode (`burst_load: true`):** All decoded data gets timestamp `0.0`, causing `DataIntegration` to treat everything as arriving simultaneously at time zero — effectively pre-loading the entire file upfront. Used for static data like ephemeris, antenna phase centers, DCB corrections.

---

## 2. Timestamp loading in `files_reading.cpp:84-92`

**Q:** Is it loading all timestamps in each `file_readers_` at once?

No. It is a time-gated incremental read:

- `reader->get(data, load_timestamp)` returns at most **one** item per call, only if `item.timestamp <= load_timestamp`.
- The `while` on line 84 drains only data due within the current window.
- After all readers are drained, `load_timestamp += step_` advances the simulated clock.

Pattern: slide a time window by `step_` (default 10 ms), drain all sensors within it each iteration.

---

## 3. GNSS/IMU timestamp synchronization in `files_reading.cpp`

**Q:** Does `files_reading` sync GNSS and IMU timestamps?

No. `FilesReading` only provides a time-windowed feed — it advances a 10 ms clock and pushes whatever data is due. Actual sensor synchronization happens downstream:

- `ImuEstimatorBase` pre-integrates IMU between GNSS epochs.
- `MultiSensorEstimating` holds a measurement addin queue that aligns data by timestamp before `addMeasurement()`.
- `GnssEstimatorBase` aligns GNSS observation epochs with nearest IMU state.

---

## 4. Step size vs IMU rate (`step_ = 10 ms`, IMU at 5 ms)

**Q:** Does a 10 ms step cause some 5 ms IMU data to be missed?

No. The `while` loop drains ALL data up to `load_timestamp` per iteration. With 5 ms IMU and 10 ms step, each outer iteration reads two IMU samples. `step_` controls simulated time per iteration, not how many samples are read.

---

## 5. Callback format at `files_reading.cpp:92`

**Q:** What data format should the callback use?

Signature: `void(const std::string& tag, const std::shared_ptr<DataCluster>& data)`

`DataCluster` is a union-like struct. All registered `DataIntegration` subclasses receive the same broadcast; each checks its own field:

| Subclass | Field checked | Passes to |
|---|---|---|
| `GnssDataIntegration` | `data->gnss` | `handleGNSS()` |
| `ImuDataIntegration` | `data->imu` | `handleIMU()` |
| `ImageDataIntegration` | `data->image` | `handleImage()` |
| `SolutionDataIntegration` | `data->solution` | `handleSolution()` |

All four subclasses are always registered; each acts as a type filter.

---

## 6. Debugger: setting breakpoints for `dataCallback`

Set breakpoints in `src/stream/data_integration.cpp` at:

- Line 72 — `GnssDataIntegration::dataCallback`
- Line 501 — `ImuDataIntegration::dataCallback`
- Line 553 — `ImageDataIntegration::dataCallback`
- Line 625 — `SolutionDataIntegration::dataCallback`

Use **F11** (Step Into) to enter a function, **F10** (Step Over) to skip, **Shift+F11** (Step Out) to return to caller, **F5** (Continue) to run to next breakpoint.

---

## 7. Reading a call stack

Read **bottom to top**. Ignore all `std::__invoke`, `std::_Bind`, `std::function`, `std::thread` frames — they are C++ plumbing for `std::bind`/`std::function` dispatch. Only focus on frames with `/workspace/src/...`.

Example from `ImuDataIntegration::dataCallback`:
```
FilesReading::run() :92
    → callback(tag, data)   [std::function + std::bind boilerplate]
        → ImuDataIntegration::dataCallback() :501
```

---

## 8. Call stack map: `imuIntegration` during initialization

```
OS thread start
    └─ EstimatingBase::run()                              estimating.cpp:113
        └─ MultiSensorSingleThreadEstimating::process()   :539
            └─ processEstimator()                          :679
                └─ GnssImuLcEstimator::addMeasurement()   lc_estimator.cpp:49
                    └─ GnssImuInitializer::addMeasurement()   initializer.cpp:60
                        └─ addGnssSolutionMeasurement()        :228
                            └─ putMeasurementAndStateToGraph() :361
                                └─ ImuEstimatorBase::imuIntegration()  :74
                                    → ImuError::propagation()
```

Key notes:
1. This is the **estimator thread** (`EstimatingBase::run`), not the `FilesReading` thread.
2. Integration is triggered by a **GNSS epoch**, not by IMU arrival.

---

## 9. `rotateImuToBody` overloads (`include/gici/imu/imu_estimator_base.h:60-106`)

**Q:** Why are there many definitions? Which is called at `multisensor_single_thread_estimating.cpp:151`?

| Signature | Type | Uses |
|---|---|---|
| `rotateImuToBody(Vector3d)` | instance | `T_BI_` member |
| `rotateImuToBody(Vector3d, options)` | static | computes from options |
| `rotateStdImuToBody(Vector3d, options)` | static | rotates covariance std devs |
| `rotateImuToBody(Transformation)` | instance | `T_BI_` member |
| `rotateImuToBody(Transformation, options)` | static | computes from options |

- **Instance methods**: used at runtime when estimator object already exists.
- **Static methods**: used during initialization, before any estimator object exists.

At line 151: called as `ImuEstimatorBase::rotateImuToBody(gnss_extrinsics, imu_base_options_)` — `gnss_extrinsics` is `Vector3d`, called via class scope → resolves to **static overload at line 76**.

---

## 10. Core breakpoints in `gnss_imu_initializer.cpp`

| Line | Function | Purpose |
|---|---|---|
| 44 | `addMeasurement()` | Entry: receives IMU, GNSS solution, or raw GNSS |
| 303 | `slowMotionInitialization()` | Estimates initial pitch/roll and gyro bias from stationary IMU. Gates entire initialization via `zero_motion_finished_` |
| 234 | `estimate()` | Runs Ceres optimizer, sets `finished_ = true` |
| 252 | `arrangeToEstimator()` | Transfers initialized states to main estimator's sliding window |

Flow:
```
addMeasurement() repeatedly
    → slowMotionInitialization()  (waits for stationary convergence)
    → addGnssSolutionMeasurement() (fills dynamic window)
        → estimate()              (Ceres solve, sets finished_=true)
            → arrangeToEstimator() (hands off to main estimator)
```

---

## 11. IMU accumulation vs integration

**Two separate steps:**

**Accumulation** — raw samples stored in buffer, no math:
```
handleTimePropagationSensors()
    → estimator_->addMeasurement()
        → GnssImuLcEstimator::addMeasurement()
            → addImuMeasurement()
                → imu_measurements_.push_back()   ← stored here
```
Also rotates measurements from IMU frame to body frame (`rotateImuToBody`) on storage.

**Integration** — on demand when GNSS epoch arrives:
```
putMeasurementAndStateToGraph()   (initializer.cpp:361)
    → imuIntegration(gnss[i-1].timestamp, gnss[i].timestamp, ...)
        → ImuError::propagation()   ← actual Runge-Kutta integration
```

Breakpoints:
- `imu_estimator_base.cpp:47` — where each IMU sample lands in the buffer
- `imu_estimator_base.cpp:74` — where `ImuError::propagation()` is called

---

## 12. `t_start` origin in `ImuError::propagation`

`t_start` comes directly from GNSS solution timestamps (`gnss_imu_initializer.cpp:360-361`):
```cpp
double last_timestamp = gnss_solution_measurements_[i - 1].timestamp;
imuIntegration(last_timestamp, timestamp, T_WS, speed_and_bias);
```

Integration window is always **GNSS epoch to GNSS epoch**:
```
GNSS[i-1] ──── integrate IMU ────  GNSS[i]
  t_start = gnss[i-1].timestamp
  t_end   = gnss[i].timestamp
```

---

## 13. Time boundary handling (`imu_error.cpp:378-396`)

**Normal case** — `t_end_adjusted` beyond `nexttime`:
```
imu[i]          imu[i+1]
  |<---- dt ------>|
time           nexttime    (used as-is)
```

**Clipping case** — `t_end_adjusted` falls inside an IMU interval:
```
imu[i]    t_end_adjusted    imu[i+1]
  |<--------- interval -------->|
  |<--- dt --->|
time       nexttime(snapped)

r = dt / interval
omega_S_1 = lerp(omega_S_0, omega_S_1, r)
acc_S_1   = lerp(acc_S_0,   acc_S_1,   r)
```

**Skip case** — `dt <= 0`: time already past this sample, continue to next.

Purpose: ensures integration uses the **exact** `[t_start, t_end]` window by linearly interpolating IMU values at boundary edges.

---

## 14. IMU kinematic equations (`imu_error.cpp:435-457`)

Lines 435–457 implement the standard IMU kinematic equations discretized with the **trapezoidal rule**:

```
ω_true = 0.5*(ω₀+ω₁) - b_g          (midpoint gyro, bias-corrected)
a_true = 0.5*(a₀+a₁) - b_a          (midpoint accel, bias-corrected)

dq         = exp(ω_true · dt)        (incremental rotation quaternion)
ΔQ        *= dq                       (accumulated rotation)
∫C dt     += 0.5*(C+C₁)*dt
∫Ca dt    += 0.5*(C+C₁)*a_true*dt
∫∫C dt²   += ∫C*dt + 0.25*(C+C₁)*dt²
∫∫Ca dt²  += ∫Ca*dt + 0.25*(C+C₁)*a_true*dt²
```

Final state update (lines 522–531):
```
p₁ = p₀ + v₀·Δt + C_WS₀·(∫∫Ca dt²) - 0.5·g·Δt²
v₁ = v₀         + C_WS₀·(∫Ca dt)   - g·Δt
q₁ = q₀ * ΔQ
```

---

## 15. Quaternion exponential map (`imu_error.cpp:440-444`)

**Q:** What is the purpose of `theta_half`, `sinc_theta_half`, `cos_theta_half`, and `dq`?

These compute the **quaternion exponential map** — converting angular velocity to a rotation quaternion:

A rotation of angle `θ` around axis `n̂`:
```
dq = [ cos(θ/2),  sin(θ/2)·n̂ ]
```

For IMU integration over `dt`:
```
θ/2 = ‖ω_true‖ · 0.5 · dt       ← theta_half
```

Vector part uses `sinc` to avoid division by zero when `‖ω_true‖ → 0`:
```
sin(θ/2)·n̂ = sin(θ/2)/‖ω_true‖·0.5·dt · ω_true
            = sinc(θ/2) · ω_true · 0.5·dt
```

`sinc(x) = sin(x)/x` with `sinc(0) = 1` is numerically stable at rest.

Final quaternion:
```
dq.vec() = sinc(θ/2) · ω_true · 0.5·dt    (vector part = sin(θ/2)·n̂)
dq.w()   = cos(θ/2)                         (scalar part)
```

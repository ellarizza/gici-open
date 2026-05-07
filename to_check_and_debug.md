# Debugging: Why Camera Does Not Converge in GNSS/IMU/Camera SRR

## 1. Visual Initialization Gate (most likely cause)

**File:** `src/fusion/gnss_imu_camera_srr_estimator.cpp:204-207`

Visual initialization only proceeds when:
- At least 2 keyframes have been collected
- Yaw std from GNSS/IMU covariance is **below** `min_yaw_std_init_visual * D2R`

**What to check:**
- Print or log `std_yaw` at runtime to see if it ever drops below the threshold
- Current value: `min_yaw_std_init_visual: 5.0` (degrees)
- If `std_yaw` never goes below 5 degrees, visual never initializes → try **raising** the threshold (e.g., `10.0` or `20.0`) to allow earlier initialization
- Check in the log: if Sensor type never becomes 3, initialization is stuck here

---

## 2. Keyframe Selection Too Sparse

**Config params:**
```yaml
kfselect_min_dt: 1.0         # only 1 keyframe per second
min_observation_stable: 20   # feature must survive 20 keyframes (~20 sec) to be stable
```

**What to check:**
- With a 30fps camera, only 1 in 30 frames is used as a keyframe
- A feature needs ~20 seconds of continuous tracking to become stable → very strict
- Try: `kfselect_min_dt: 0.5` and `min_observation_stable: 10`

---

## 3. `str_imu not registered` Error (194k+ occurrences)

**Log evidence:** `data_integration.cpp:514] Formator tag str_imu not registered!`

**What to check:**
- The `ImuDataIntegration::behaviors_` map does not contain `str_imu`
- This means the registered callback path for IMU data is silently dropping samples
- Compare the yaml structure of `input_tags` / `str_imu_roles` against a known working `gnss_imu_camera_srr` config (e.g., `option/pseudo_real_time_estimation_SRR.yaml`)
- Even though the estimator still runs (IMU arrives via another path), this may cause IMU gaps that affect IMU pre-integration quality and visual initialization

---

## 4. IMU Timing Issue Leading to Crash

**Log evidence:**
```
imu_error.cpp:323] Last IMU measurement not new enough: 1776832456.386 vs 1776832456.272
imu_error.cpp:78]  Last IMU measurement not new enough: 1776832456.586 vs 0.000000
signal_handle.cpp:24] Received a segment fault exception!
```

**What to check:**
- The IMU binary file (`imu.bin`) ends at timestamp `1776832456.272` while GNSS data continues further
- This is likely an end-of-dataset mismatch — trim the GNSS/image data to match the IMU end time, or record longer IMU data
- The zero timestamp (`vs 0.000000`) suggests a corrupted or uninitialized IMU state when the buffer runs out

---

## 5. IMU-Camera Time Delay Sign Convention

**What was fixed:** Kalibr outputs `shift` as `t_imu = t_cam + shift`, but GICI defines `delay_imu_cam = t_cam - t_imu`. These are opposite in sign.

**Confirmed fix:**
```yaml
delay_imu_cam: -0.01485452717812115   # negated from Kalibr value
```
**Verify** this is correctly applied in the current yaml before running again.

---

## 6. Camera-IMU Extrinsics (T_B_C)

**What to check:**
- T_B_C from Kalibr is the transformation from camera frame to body (IMU) frame
- Verify GICI uses the same convention (camera → body), not body → camera
- Re-orthogonalize the rotation matrix if it was manually entered — the code does this automatically via SVD (`ncamera_yaml_serialization.cpp:80-83`)
- A wrong T_B_C produces huge reprojection errors (>>100 px), which would give costs of 1e6+

---

## 7. Feature Tracking Quality

**What to check:**
- Look for `feature_handler.cpp` log lines showing number of detected/tracked features per frame
- If feature count is consistently low (< 20), the scene may be textureless or images are blurry
- Tune: `max_features_per_frame`, `cell_size` (smaller = more features), `threshold_shitomasi`
- Verify image resolution matches yaml: `width: 640, height: 360`
- Verify `step` (channels): the log shows `ImagePackFormator: Unable to load step. Using default instead.` — add `step: 1` (grayscale) or `step: 3` (color) explicitly to the formator config

---

## 8. GNSS Antenna Extrinsics

```yaml
gnss_extrinsics: [-0.125, 0.0, -0.475]  # meters, in body/IMU frame
```

**What to check:**
- Measure this physically and verify it is correct
- A wrong lever arm introduces a position bias that the estimator cannot correct for
- Use `gnss_extrinsics_initial_std: [0.05, 0.05, 0.05]` to allow some estimation flexibility

---

## 9. Visual Initialization Never Completes (debugged with std::cout)

**File:** `src/fusion/gnss_imu_camera_srr_estimator.cpp:190-243`

**Observed behavior:** Added `std::cout << std_yaw << "\n"` at line 207. Multiple printouts confirm
`visualInitialization` is being called repeatedly, meaning `visual_initialized_` **never becomes true**.

**Printed std_yaw values (radians):**
```
0.0341633  ← passes threshold (< 0.0873 rad = 5°) → initialization attempted
0.12488 → 0.20114  ← all fail at line 208 (above threshold)
0.0475026  ← passes threshold → initialization attempted again
```

**Conclusion:** Initialization was attempted twice but never completed. The failure must be
inside lines 210–237, after the threshold check passes.

**Next debug step — add two more prints:**
```cpp
// after line 208:
std::cout << "attempting visual init\n";

// after line 233 (after initializeLandmarks):
std::cout << "landmarks initialized\n";
```

- If `"attempting visual init"` prints but `"landmarks initialized"` does **not** → crash at
  `CHECK(found)` on line 230, meaning no GNSS solution in `init_solution_store_` matches the
  keyframe timestamp. Likely caused by IMU data gaps from the `str_imu not registered` issue.
- If neither prints → `visual_initialized_` was set to true at some point but then **reset**
  elsewhere in the estimator. Search for any reset of `visual_initialized_` in the codebase.

**Note on duplicate values** (e.g., `0.146659` appearing 4 times): these are consecutive
non-keyframe frames where std_yaw hasn't changed — all return false at line 208, not attempts.

---

## Summary: Recommended Investigation Order

1. Check log for `Sensor type: 3` — if never appears, visual never initialized (→ items 1, 2)
2. Raise `min_yaw_std_init_visual` to allow earlier camera activation (→ item 1)
3. Fix `str_imu not registered` by comparing yaml role config with working example (→ item 3)
4. Add explicit `step` to ImagePackFormator config (→ item 7)
5. Verify `delay_imu_cam` sign is negated from Kalibr value (→ item 5)
6. Verify `T_B_C` convention matches GICI expectation (→ item 6)
7. Check IMU/GNSS dataset time alignment (→ item 4)

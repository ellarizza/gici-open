Plan: Add Stereo Camera Support to GICI Visual Odometry
Context
GICI currently only supports monocular cameras. The codebase already has CameraRole::StereoMajor/StereoMinor enums and the third-party SVO library has full stereo support (StereoTriangulation, StereoInit, FrameHandlerStereo), but they are not wired into GICI's pipeline. Every layer from data integration to the backend estimator has explicit mono-only guards or hardcoded at(0) camera access.

The goal is to enable stereo visual odometry by leveraging SVO's existing StereoTriangulation for instant landmark depth at keyframes, while keeping temporal LK tracking on the left camera for frame-to-frame correspondence.

Design principle: Temporal tracking runs on camera 0 (left) only. Stereo matching runs at keyframes to initialize landmarks with metric depth. Both cameras contribute reprojection errors to the backend factor graph. Both cameras share the same body pose T_WS but have separate camera extrinsics T_SC0, T_SC1.

Files to Modify
File	Risk	Summary
include/gici/estimate/estimator_types.h	Low	EstimatorDataCluster: single image → image vector
include/gici/utility/svo.h	Low	Add StereoTriangulation type aliases
src/stream/data_integration.cpp	Low	Remove mono-only rejection in handleImage()
include/gici/fusion/multisensor_estimating.h	Med	Add stereo pairing buffer; update image null checks
src/fusion/multisensor_estimating.cpp	Med	Stereo image pairing + pass image vector to frontend
include/gici/vision/feature_handler.h	Med	Add stereo members, StereoTriangulationOptions, isStereo()
src/vision/feature_handler.cpp	Med-High	Add processFrameStereo(), stereoTriangulateLandmarks()
include/gici/vision/visual_estimator_base.h	Med	camera_extrinsics_id_ → camera_extrinsics_ids_ map
src/vision/visual_estimator_base.cpp	Med-High	Per-camera extrinsics in reprojection errors
src/fusion/gnss_imu_camera_srr_estimator.cpp	Med	Create per-camera extrinsics; add right-camera reproj errors
src/fusion/spp_imu_camera_rrr_estimator.cpp	Med	Same pattern as SRR
src/fusion/rtk_imu_camera_rrr_estimator.cpp	Med	Same pattern as SRR
Step-by-step Changes
Step 1: EstimatorDataCluster — carry stereo image pairs
File: include/gici/estimate/estimator_types.h (lines 528-577)

Replace std::shared_ptr<cv::Mat> image (line 561) with std::vector<std::shared_ptr<cv::Mat>> images
Replace CameraRole image_role (line 571) with std::vector<CameraRole> image_roles
Update single-image constructor (lines 541-544) to populate vectors with one element for backward compatibility
Add new constructor accepting vectors of images and roles
Update all downstream checks: data.image != nullptr → !data.images.empty(), data.image → data.images[0] (in multisensor_estimating.h lines 136-156 and throughout multisensor_estimating.cpp)
Step 2: SVO type aliases
File: include/gici/utility/svo.h

Add:


using StereoTriangulation = svo::StereoTriangulation;
using StereoTriangulationOptions = svo::StereoTriangulationOptions;
And the include: #include "svo/stereo_triangulation.h"

Step 3: Data integration — accept stereo roles
File: src/stream/data_integration.cpp (lines 570-579)

Remove the guard that rejects non-Mono roles (lines 574-577)
Accept StereoMajor and StereoMinor in addition to Mono
Each camera stream still sends images individually with its own role. Pairing happens downstream.
Step 4: Stereo image pairing in frontend thread
File: include/gici/fusion/multisensor_estimating.h

Add members:


std::map<double, EstimatorDataCluster> stereo_pair_buffer_;
double stereo_sync_tolerance_ = 0.002; // 2ms timestamp tolerance
File: src/fusion/multisensor_estimating.cpp

In handleFrontendSensors() (lines 707-715):

For Mono role: push directly to image_frontend_measurements_ (unchanged)
For StereoMajor or StereoMinor: look for a matching timestamp in stereo_pair_buffer_. If found, combine into a single EstimatorDataCluster with images = {left, right} and push to image_frontend_measurements_. If not found, buffer and wait. Clean stale entries (>0.5s old).
In runImageFrontend() (lines 865-939):

Remove mono-only guard (lines 876-880). Accept mono (1 image) or stereo (2 images).
At lines 910-914, pass the full image vector:

feature_handler_->addImageBundle(front_measurement.images, timestamp);
addImageBundle already loops over imgs.size() and creates one Frame per camera using cams_->getCameraShared(i) (feature_handler.cpp line 56-65). No change needed in addImageBundle itself.
Step 5: FeatureHandler — stereo-aware frontend
File: include/gici/vision/feature_handler.h

Add to FeatureHandlerOptions: StereoTriangulationOptions stereo_options;
Add members to FeatureHandler:

StereoTriangulationPtr stereo_triangulator_;
bool is_stereo_ = false;
Add methods: bool processFrameStereo();, void stereoTriangulateLandmarks(const FramePtr& frame0, const FramePtr& frame1);, bool isStereo() const { return is_stereo_; }
File: src/vision/feature_handler.cpp

Constructor (lines 23-36): After creating detector/tracker/initializer, add:


is_stereo_ = (cams_->numCameras() == 2);
if (is_stereo_) {
  stereo_triangulator_ = std::make_shared<StereoTriangulation>(
    options.stereo_options, detector_);
}
processFrameBundle() (lines 598-603): Change to dispatch:


if (is_stereo_) return processFrameStereo();
return processFrame();
New processFrameStereo():


bool FeatureHandler::processFrameStereo() {
  detector_->grid_.reset();
  if (frame_bundles_.size() > 1) trackFeatures();  // temporal tracking on cam0
  detectFeatures(getCurrent(frame_bundles_)->at(0)); // detect on cam0
  if (!needKeyFrame(map_->getLastKeyframe(), curFrame())) return true;
  setKeyFrame(curFrames());
  // Stereo triangulation at keyframes for instant depth
  stereoTriangulateLandmarks(
    getCurrent(frame_bundles_)->at(0), getCurrent(frame_bundles_)->at(1));
  return true;
}
New stereoTriangulateLandmarks(): Calls stereo_triangulator_->compute(frame0, frame1) which does: detect features in frame0, epipolar search in frame1, triangulate 3D points, create landmarks with observations in both frames (see third_party/rpg_svo/src/svo/stereo_triangulation.cpp lines 23-138). Then mark successfully triangulated features as seeds.

setKeyFrame() (lines 462-491): After line 478, also mark right frame as keyframe if stereo:


if (frame_bundle->size() > 1) frame_bundle->at(1)->setKeyframe();
initializeLandmarks() (lines 493-561): No change needed. Already skips landmarks that are already seeds (isSeed check on line 507), so stereo-initialized landmarks are untouched. Temporal triangulation acts as fallback for features missed by stereo.

Step 6: VisualEstimatorBase — per-camera extrinsics
File: include/gici/vision/visual_estimator_base.h

Replace line 194 BackendId camera_extrinsics_id_; with:

std::map<size_t, BackendId> camera_extrinsics_ids_;
Add accessor: BackendId getCameraExtrinsicsId(size_t cam_idx = 0) const;
Change addCameraExtrinsicsParameterBlock signature to accept size_t cam_idx = 0
File: src/vision/visual_estimator_base.cpp

addCameraExtrinsicsParameterBlock (lines 29-41): Use changeIdType(pose_id, IdType::cExtrinsics, cam_idx) instead of changeIdType(pose_id, IdType::cExtrinsics). The BackendId system already has BITS_CAMERA_IDX (bits 6-13) for this purpose (estimator_types.h line 77).

addReprojectionErrorResidualBlock (lines 117-170): At line 124, cam_idx = frame->getNFrameIndex() is already extracted but unused. Use it:


BackendId extrinsics_id = getCameraExtrinsicsId(cam_idx);
// ... use extrinsics_id instead of camera_extrinsics_id_ at line 161
getCameraExtrinsicsEstimate (lines 542-549): Add size_t cam_idx = 0 parameter.

Step 7: Backend estimators — create per-camera extrinsics and right-camera reprojection errors
All three estimator files follow the identical pattern. Changes for each:

Files:

src/fusion/gnss_imu_camera_srr_estimator.cpp (lines 155-161)
src/fusion/spp_imu_camera_rrr_estimator.cpp (lines 204-209)
src/fusion/rtk_imu_camera_rrr_estimator.cpp (lines 253-258)
In addImageMeasurementAndState():

Replace single extrinsics creation with a loop:


size_t num_cameras = curFrameBundle()->size();
for (size_t cam_idx = 0; cam_idx < num_cameras; cam_idx++) {
  if (camera_extrinsics_ids_.find(cam_idx) == camera_extrinsics_ids_.end()) {
    FramePtr& cam_frame = curFrameBundle()->frames_.at(cam_idx);
    camera_extrinsics_ids_[cam_idx] =
      addCameraExtrinsicsParameterBlock(bundle_id, cam_frame->T_imu_cam(), cam_idx);
    addCameraExtrinsicsResidualBlock(camera_extrinsics_ids_[cam_idx],
      cam_frame->T_imu_cam(),
      visual_base_options_.camera_extrinsics_initial_std.head<3>(),
      visual_base_options_.camera_extrinsics_initial_std.tail<3>() * D2R);
  }
}
After addReprojectionErrorResidualBlocks(states_[index], curFrame()), add:


if (curFrameBundle()->size() > 1) {
  addReprojectionErrorResidualBlocks(states_[index], curFrameBundle()->frames_.at(1));
}
Marginalization: No changes needed. Camera extrinsics are constant (not marginalized). Reprojection error residuals reference different extrinsics IDs per camera, which are handled correctly by the existing marginalization logic.

Key Invariants
Body pose shared across cameras. Both stereo cameras share T_WS. Only T_SC differs.
Temporal tracking on left camera only. LK tracking runs cam0→cam0 across time. Right camera used only for stereo matching at keyframes.
BackendId camera index bits already exist. BITS_CAMERA_IDX (bits 6-13) in estimator_types.h line 77. No new ID infrastructure needed.
Backward compatibility. When CameraBundle has 1 camera, all code paths remain unchanged (loops run once, maps have single entry at key 0).
Verification
Compile test: Build GICI with existing mono configuration. Verify no regressions.
Mono regression test: Run existing mono test datasets (e.g., tennis court). Verify identical results.
Stereo test: Create a stereo YAML config with two camera streams (left/right), two cameras in camera_parameters, and stereo_major/stereo_minor roles. Run with stereo data and verify:
Both images reach the frontend (log check)
StereoTriangulation initializes landmarks at keyframes (log: landmark count)
Both cameras contribute reprojection errors to factor graph (log: residual count)
Position solution converges





1. Data Flow Overview

Raw bytes from stream
  → ImagePackFormator: decode frame, extract timestamp
    → ImageDataIntegration: convert to cv::Mat
      → image_frontend_measurements_ queue
        → runFrontend() thread (FeatureHandler)
          → FrameBundle with features & landmarks
            → Backend estimator (GnssImuCameraSrrEstimator)
              → Factor graph optimization (Ceres)
2. Frontend: What Happens to Each Image
The frontend runs in a dedicated thread (multisensor_estimating.cpp:904-935) and does the following for each frame:

a) Add image and get pose prior
If the backend already has a pose estimate at this timestamp (from GNSS+IMU), it is attached to the frame as a prior (multisensor_estimating.cpp:910-914):


if (!estimator_->getPoseEstimateAt(timestamp, T_WS)) {
  ret = feature_handler_->addImageBundle({image}, timestamp);
} else {
  ret = feature_handler_->addImageBundle({image}, timestamp, {T_WS});
}
b) Feature detection
Corner features are detected on image pyramids using the SVO detector (feature_handler.cpp:237-276). Each detected feature creates a new Point (3D landmark placeholder at zero position) and gets a unique track_id.

c) Feature tracking (LK optical flow)
Features from the previous frame are tracked into the current frame using Lucas-Kanade optical flow (feature_handler.cpp:279-302). If a rotation prior is available (from the GNSS/IMU pose), it is used to predict feature positions and improve tracking.

d) Keyframe selection
A frame becomes a keyframe if any of these criteria are met (feature_handler.cpp:178-233):

Criterion	Default	Condition
Too few tracked features	kfselect_min_numkfs	Feature count drops too low
Rotation angle	kfselect_min_angle (10 deg)	Enough rotation from last keyframe
Translation distance	kfselect_min_dist_metric (1.5 m)	Enough movement (requires global scale)
Pixel disparity	kfselect_min_disparity (10 px)	Enough pixel motion (before global scale)
Time elapsed	kfselect_min_dt (2.0 s)	Maximum time without a keyframe
e) Pose optimization (frontend-local)
For each frame, a mini optimization is run using existing triangulated landmarks to estimate the current frame pose (feature_handler.cpp:305-420). This uses reprojection errors with a Cauchy loss, solving for the frame pose while holding landmarks fixed.

f) Landmark triangulation
At each keyframe, uninitialized landmarks are triangulated using two-view geometry (feature_handler.cpp:494-561). Requirements:

Sufficient pixel disparity (min min_disparity_init_landmark)
Sufficient baseline translation (min min_translation_init_landmark)
Sufficient parallax angle (min min_parallax_angle_init_landmark)
Positive depth (> 0.1 m)
3. What the Backend Needs Before Fusion
The SRR estimator requires a two-phase initialization before camera data participates in fusion:

Phase 1: GNSS/IMU initialization
The GnssImuInitializer must converge first (gnss_imu_camera_srr_estimator.cpp:47-57). Until this finishes, all image data is ignored. This provides initial position, velocity, orientation, and IMU biases.

Phase 2: Visual initialization
Once GNSS/IMU is initialized, visual initialization begins (gnss_imu_camera_srr_estimator.cpp:181-234):

Wait for yaw convergence: The GNSS/IMU yaw standard deviation must drop below min_yaw_std_init_visual (default 0.5 deg). This ensures the orientation is accurate enough to provide correct scale to visual landmarks.

Collect 2 keyframes: Stores keyframes along with GNSS/IMU solutions at corresponding times.

Set keyframe poses from GNSS/IMU: For each stored keyframe, the closest GNSS/IMU solution is found and IMU-propagated to the exact keyframe timestamp to get an accurate pose.

Triangulate landmarks with known scale: Because the poses come from GNSS/IMU (metric scale), landmark triangulation produces correctly-scaled 3D points. This is why setGlobalScaleInitialized() is called — keyframe selection then uses metric distance/angle criteria instead of pixel disparity.

Add both keyframes to the graph: Two addImageMeasurementAndState calls inject the initial visual states.

4. Steady-State Fusion: What Measurements Enter the Factor Graph
Once initialized, each image frame adds these residual blocks to the Ceres factor graph:

For every frame (keyframe or not):
Reprojection error residuals for all visible in-graph landmarks (visual_estimator_base.cpp:117-170):
Measurement: 2D pixel coordinates (u, v)
Error: difference between observed and reprojected pixel position
Information matrix scaled by pyramid level and landmark maturity:
Stable landmarks (>20 observations): 1 / (stable_feature_error_std)²
New landmarks: 1 / (feature_error_std)² (10x less weight)
At keyframes only:
New landmark parameter blocks with initial triangulated 3D positions (visual_estimator_base.cpp:44-115)
At least 2 reprojection observations per new landmark (current + previous keyframe), otherwise the landmark is rejected
Once (at first image state):
Camera extrinsics (T_camera_imu) parameter block with a prior residual (gnss_imu_camera_srr_estimator.cpp:155-161)
From the other sensors at the same time:
GNSS position & velocity residuals (loose-coupled solution)
IMU preintegration residuals between consecutive states
ZUPT (zero velocity update) if stationary
NHC/HMC (non-holonomic / heading constraint) if car motion mode
5. After Optimization
After Ceres solves the graph (gnss_imu_camera_srr_estimator.cpp:237-298):

Landmark positions are updated back to the frontend map (visual_estimator_base.cpp:519-532)
Frame poses are updated in the frontend (visual_estimator_base.cpp:535-539)
Outlier landmarks are rejected if reprojection residual exceeds threshold, and the landmark is removed from the graph
Divergence detection: If too many landmarks are rejected consecutively, the estimator flags as diverged
Marginalization: Old keyframes and their associated states/landmarks are marginalized out to keep the sliding window bounded (default max_keyframes = 5)
Summary
In loose coupling (SRR), the camera's role is to provide relative geometric constraints (feature tracks and 3D landmarks) that complement the absolute position from GNSS and the high-rate motion model from IMU. The key prerequisites before camera fusion can begin are:

GNSS/IMU must be fully initialized (position, velocity, orientation, biases)
Yaw must be converged (< 0.5 deg std)
Two keyframes with sufficient parallax must be observed
Landmark triangulation must succeed with GNSS/IMU-derived metric scale

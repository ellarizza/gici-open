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
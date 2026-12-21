/**
 * @file tracking_mode.h
 * @brief Translate VSLAM session status to the published tracking mode.
 */
#ifndef TRACKING_MODE_H
#define TRACKING_MODE_H

namespace vio
{
// Pose validity takes precedence over the configured mode and fusion state.
// The caller obtains fusion_active from spacemit_vslam after Track(), not IMU receipt.
// visual_only_fallback marks the frame whose visual-inertial update was rejected
// and whose pose is the frontend's visual-only pose (VO) until the estimator recovers.
inline const char* TrackingModeLabel(bool pose_valid, bool use_imu, bool fusion_active,
    bool imu_state_available, bool visual_only_fallback = false)
{
    if (!pose_valid)
        return "LOST";
    if (!use_imu)
        return "VO";
    if (fusion_active)
        return "VIO";
    if (visual_only_fallback)
        return "VO";
    return imu_state_available ? "IMU ONLY" : "VO - IMU INIT";
}
}  // namespace vio

#endif  // TRACKING_MODE_H

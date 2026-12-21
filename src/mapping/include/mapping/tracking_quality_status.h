/**
 * @file tracking_quality_status.h
 * @brief Interpret VIO tracking status for the mapping frontend.
 */
#ifndef TRACKING_QUALITY_STATUS_H
#define TRACKING_QUALITY_STATUS_H

#include <cstdint>
#include <limits>

namespace mapping_ros
{
// Same-frame functional quality only. Each optional observation has availability.
struct TrackingQualityStatus
{
    bool available = false;
    bool pose_valid = false;
    bool prediction_available = false;
    bool prediction_active = false;
    std::uint32_t prediction_streak = 0;
    float prediction_span_ms = 0.0F;
    bool reprojection_available = false;
    float reprojection_rmse_px = std::numeric_limits<float>::quiet_NaN();
};
}  // namespace mapping_ros
#endif  // TRACKING_QUALITY_STATUS_H

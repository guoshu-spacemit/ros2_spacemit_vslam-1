// Check tracking labels for invalid, visual and inertial states.
#include <cassert>
#include <string_view>

#include "vio/tracking_mode.h"

using vio::TrackingModeLabel;

int main()
{
    // Invalid pose always wins over the configured mode and fusion state.
    assert(std::string_view(TrackingModeLabel(false, true, true, true)) == "LOST");
    assert(std::string_view(TrackingModeLabel(false, false, false, false)) == "LOST");
    // A session configured without IMU reports VO.
    assert(std::string_view(TrackingModeLabel(true, false, false, false)) == "VO");
    assert(std::string_view(TrackingModeLabel(true, true, true, true)) == "VIO");
    assert(std::string_view(TrackingModeLabel(true, true, false, true)) == "IMU ONLY");
    assert(std::string_view(TrackingModeLabel(true, true, false, false)) == "VO - IMU INIT");
    // VO fallback: the estimator rejected this frame and the pose is the
    // frontend's visual-only pose until the estimator recovers.
    assert(std::string_view(TrackingModeLabel(true, true, false, true, true)) == "VO");
    assert(std::string_view(TrackingModeLabel(true, true, false, false, true)) == "VO");
    assert(std::string_view(TrackingModeLabel(true, true, true, true, true)) == "VIO");
    return 0;
}

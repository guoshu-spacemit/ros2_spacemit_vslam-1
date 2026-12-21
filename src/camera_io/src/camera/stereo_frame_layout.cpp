/**
 * @file stereo_frame_layout.cpp
 * @brief Select the source crops for cam0 and cam1 without changing the full frame.
 */
#include "stereo_frame_layout.h"

#include <cstdlib>
#include <stdexcept>
#include <utility>

#include "camera_mpp_config.h"

namespace camera_io::detail
{
namespace
{

constexpr int kMetadataWidth = 160;
constexpr int kEyeWidth = 1920;
constexpr int kFrameHeight = 1200;
constexpr int kFirstEyeX = kMetadataWidth;
constexpr int kSecondEyeX = kFirstEyeX + kEyeWidth;
constexpr int kFrameWidth = kSecondEyeX + kEyeWidth;

bool IsUsbEye(const CropConfig& crop)
{
    return (crop.x == kFirstEyeX || crop.x == kSecondEyeX) && crop.y == 0 &&
        crop.width == kEyeWidth && crop.height == kFrameHeight;
}

}  // namespace

void ConfigureStereoLayout(BridgeConfig& config, const std::string& side)
{
    if (side != "config" && side != "left" && side != "right")
        throw std::invalid_argument("left_eye_side must be config, left or right");

    if (!config.decode_enabled)
        return;

    const bool packed_usb = config.width == kFrameWidth && config.height == kFrameHeight;
    auto& left = config.left.crop;
    auto& right = config.right.crop;
    if (config.full_only)
    {
        if (!packed_usb)
            return;
        // Legacy full-only USB profiles omit both eye crops and use cam0 on the right.
        if (left.width == 0 && right.width == 0)
        {
            left = {kSecondEyeX, 0, kEyeWidth, kFrameHeight};
            right = {kFirstEyeX, 0, kEyeWidth, kFrameHeight};
        }
    }
    if (packed_usb && config.full_enabled &&
        (!IsUsbEye(left) || !IsUsbEye(right) || left.x == right.x))
    {
        throw std::invalid_argument("4000x1200 stereo requires 1920x1200 eyes at x=160 and 2080");
    }
    if (side != "config")
    {
        if (left.y != right.y || std::abs(left.x - right.x) != left.width)
            throw std::invalid_argument("left_eye_side requires adjacent, aligned stereo crops");
        // Keep calibration, optical frames and topics attached to their physical eye.
        if ((side == "left") != (left.x < right.x))
            std::swap(left.x, right.x);
    }
}

}  // namespace camera_io::detail

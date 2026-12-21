/**
 * @file stereo_frame_layout.h
 * @brief Resolve the two logical stereo views in the original camera frame.
 */
#ifndef STEREO_FRAME_LAYOUT_H
#define STEREO_FRAME_LAYOUT_H

#include <string>

namespace camera_io::detail
{

struct BridgeConfig;

/**
 * @brief Resolve the physical eye crops before starting capture or replay.
    * @param config Validated camera profile. Only the two source crops may change.
    * @param side "config" preserves the raw JSON layout. "left"/"right" select cam0.
    * @throws std::invalid_argument if the requested stereo layout is ambiguous.
    */
void ConfigureStereoLayout(BridgeConfig& config, const std::string& side);

}  // namespace camera_io::detail

#endif  // STEREO_FRAME_LAYOUT_H

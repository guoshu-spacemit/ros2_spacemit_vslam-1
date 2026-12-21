/**
 * @file local_map_window.h
 * @brief Limit mapping updates to a moving region around the sensor.
 */
#ifndef LOCAL_MAP_WINDOW_H
#define LOCAL_MAP_WINDOW_H

#include "mapping/map_updates.h"

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace mapping_ros
{

// Single owner: the mapping worker. Radius zero preserves the unbounded map.
class LocalMapWindow
{
public:
    using Clock = std::chrono::steady_clock;

    LocalMapWindow(const mapping_ros::mapping::MapOptions& params, double radius_m, double rate_hz)
        : mapper_(params), radius_m_(radius_m)
    {
        if (!std::isfinite(radius_m) || radius_m < 0.0 ||
            radius_m > std::numeric_limits<float>::max() || !std::isfinite(rate_hz) ||
            rate_hz <= 0.0 || rate_hz > 60.0)
            throw std::invalid_argument(
                "map clearing requires finite float radius >= 0 and rate in (0,60]");
        period_ = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / rate_hz));
    }

    mapping_ros::mapping::Map& Tsdf() { return mapper_; }

    // Preserve removals outside the current camera view for both asynchronous consumers.
    mapping::Snapshot Clear(
        const mapping_ros::mapping::Vec3& center, Clock::time_point now = Clock::now())
    {
        if (radius_m_ == 0.0 || (started_ && now < next_clear_))
            return {};
        if (!std::isfinite(center.x) || !std::isfinite(center.y) || !std::isfinite(center.z))
            throw std::invalid_argument("non-finite map clearing center");
        auto removed = mapper_.ClearOutside(center, static_cast<float>(radius_m_));
        started_ = true;
        next_clear_ = now + period_;
        return removed;
    }

private:
    mapping_ros::mapping::Map mapper_;
    double radius_m_;
    Clock::duration period_{};
    Clock::time_point next_clear_{};
    bool started_{false};
};

}  // namespace mapping_ros

#endif  // LOCAL_MAP_WINDOW_H

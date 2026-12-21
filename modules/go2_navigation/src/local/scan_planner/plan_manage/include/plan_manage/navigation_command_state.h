/**
 * @file navigation_command_state.h
 * @brief Gate velocity commands on fresh odometry and localization state.
 */
// SPDX-License-Identifier: Apache-2.0
#ifndef NAVIGATION_COMMAND_STATE_H
#define NAVIGATION_COMMAND_STATE_H

#include <cstdint>

namespace scan_planner
{
// Goals and paths use separate DDS topics. A common, increasing command stamp
// prevents a delayed cancellation or route from replacing a newer local goal.
class NavigationCommandState
{
public:
    enum class Mode
    {
        kWaiting,
        kGlobalRoute,
        kLocalGoal
    };

    bool Accept(std::int32_t seconds, std::uint32_t nanoseconds, Mode mode)
    {
        if (seconds < 0 || nanoseconds >= 1000000000U)
            return false;
        const auto stamp = static_cast<std::uint64_t>(seconds) * 1000000000ULL + nanoseconds;
        if (stamp == 0 || stamp <= last_stamp_)
            return false;
        last_stamp_ = stamp;
        mode_ = mode;
        return true;
    }

    Mode GetMode() const
    {
        return mode_;
    }

    void SetMode(Mode mode)
    {
        mode_ = mode;
    }

private:
    std::uint64_t last_stamp_{0};
    Mode mode_{Mode::kWaiting};
};
} // namespace scan_planner

#endif // NAVIGATION_COMMAND_STATE_H

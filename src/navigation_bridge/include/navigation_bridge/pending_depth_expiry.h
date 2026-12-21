/**
 * @file pending_depth_expiry.h
 * @brief Bound how long unmatched depth frames wait for an image pose.
 */
#ifndef PENDING_DEPTH_EXPIRY_H
#define PENDING_DEPTH_EXPIRY_H

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <optional>

namespace navigation_bridge
{

using PendingDepthClock = std::chrono::steady_clock;

// Pending values own their imports and expose a steady-clock `received` time.
// Source timestamps may arrive out of order, so scan receipt deadlines rather
// than assuming that the first source timestamp expires first.
template <class DepthMap>
std::optional<PendingDepthClock::time_point> ExpirePendingDepths(
    DepthMap& depths, PendingDepthClock::time_point now, PendingDepthClock::duration maximum_age)
{
    std::optional<PendingDepthClock::time_point> next_expiry;
    for (auto depth = depths.begin(); depth != depths.end();)
    {
        // Match the paired-worker rule: an age equal to maximum_age is valid.
        const auto expiry = depth->second.received + maximum_age + PendingDepthClock::duration{1};
        if (now >= expiry)
            depth = depths.erase(depth);
        else
        {
            if (!next_expiry || expiry < *next_expiry)
                next_expiry = expiry;
            ++depth;
        }
    }
    return next_expiry;
}

// The existing worker waits for input or the next actual deadline. Notifications
// must also accompany a newly retained unmatched depth, because it may be the
// first pending expiry while the worker is otherwise idle.
template <class DepthMap, class Stopping, class PairReady>
void WaitForPairAndExpireDepths(std::unique_lock<std::mutex>& lock,
    std::condition_variable& changed, DepthMap& depths, PendingDepthClock::duration maximum_age,
    PendingDepthClock::time_point next_publish, Stopping stopping, PairReady pair_ready)
{
    for (;;)
    {
        const auto now = PendingDepthClock::now();
        auto deadline = ExpirePendingDepths(depths, now, maximum_age);
        const bool ready = pair_ready();
        if (stopping() || (ready && now >= next_publish))
            return;
        if (ready)
            deadline = deadline ? std::min(*deadline, next_publish) : next_publish;
        if (deadline)
            changed.wait_until(lock, *deadline);
        else
            changed.wait(lock);
    }
}

}  // namespace navigation_bridge

#endif  // PENDING_DEPTH_EXPIRY_H

/**
 * @file query_schedule.h
 * @brief Schedule localization requests during startup and recovery.
 */
#ifndef QUERY_SCHEDULE_H
#define QUERY_SCHEDULE_H

#include <chrono>
#include <optional>
#include <stdexcept>

namespace vio
{

// Pacing of saved-map relocalization queries.
//
// Queries never stop: every verified pose corrects map -> odom, also while
// navigation is LOCALIZED. Only the rate changes. Before the first verified
// pose the startup interval applies. Afterwards the reference interval
// applies, and the recovery interval replaces it while navigation is not
// LOCALIZED or once no query has matched for `recovery_after`.
class QuerySchedule
{
public:
    using Clock = std::chrono::steady_clock;
    using Duration = Clock::duration;

    QuerySchedule(Duration startup_interval, Duration reference_interval, Duration recovery_after,
        Duration recovery_interval)
        : startup_interval_(startup_interval), reference_interval_(reference_interval),
            recovery_after_(recovery_after), recovery_interval_(recovery_interval)
    {
        if (startup_interval_ < Duration::zero() || reference_interval_ < Duration::zero() ||
            recovery_after_ < Duration::zero() || recovery_interval_ < Duration::zero() ||
            recovery_interval_ > reference_interval_)
            throw std::invalid_argument(
                "query intervals must be non-negative and recovery must not exceed reference");
    }

    // Interval that applies at `now`.
    Duration Interval(Clock::time_point now, bool navigation_localized) const
    {
        if (!last_match_)
            return startup_interval_;
        if (!navigation_localized || now - *last_match_ >= recovery_after_)
            return recovery_interval_;
        return reference_interval_;
    }

    bool IsRecovering(Clock::time_point now, bool navigation_localized) const
    {
        return last_match_ && Interval(now, navigation_localized) == recovery_interval_ &&
            recovery_interval_ != reference_interval_;
    }

    // True when a new query may start at `now`.
    bool IsDue(Clock::time_point now, bool navigation_localized) const
    {
        return !last_query_ || now - *last_query_ >= Interval(now, navigation_localized);
    }

    void MarkStarted(Clock::time_point now) { last_query_ = now; }

    void Matched(Clock::time_point now) { last_match_ = now; }

    bool HasEverMatched() const { return last_match_.has_value(); }

private:
    Duration startup_interval_;
    Duration reference_interval_;
    Duration recovery_after_;
    Duration recovery_interval_;
    std::optional<Clock::time_point> last_query_;
    std::optional<Clock::time_point> last_match_;
};

}  // namespace vio

#endif  // QUERY_SCHEDULE_H

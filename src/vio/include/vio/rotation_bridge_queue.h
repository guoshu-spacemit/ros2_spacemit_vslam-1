/**
 * @file rotation_bridge_queue.h
 * @brief Select intermediate stereo frames during rapid rotation.
 */
#ifndef ROTATION_BRIDGE_QUEUE_H
#define ROTATION_BRIDGE_QUEUE_H

#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>

namespace vio
{
// Caller serializes push/take/reset. Retire imported pairs outside that lock.
// Rotation is the cumulative integral of |gyro| in radians at the image stamp.
// Start a new epoch after missing IMU coverage; never extrapolate a gap.
template <class Pair> class RotationBridgeQueue
{
public:
    using Clock = std::chrono::steady_clock;
    using Ptr = std::unique_ptr<Pair>;

    struct Motion
    {
        std::uint64_t epoch;
        double radians;
    };

    // Scheduling hint only: never feeds synthetic samples to the estimator.
    // Keep history independent of the SDK's consuming IMU queue. All methods
    // must be called under the node's IMU mutex. Use the same stamp domain
    // as IsStereoReadyLocked(), not an extra camera/IMU time correction.
    class MotionHistory
    {
        struct Sample
        {
            std::int64_t stamp;
            double rate;
            double angle;
        };

        static constexpr unsigned kCapacity = 256;
        static constexpr std::int64_t kMaxGapNs = 10000000;
        Sample samples_[kCapacity]{};
        unsigned next_{}, count_{};
        std::uint64_t epoch_{};

        const Sample& Previous(unsigned offset) const noexcept
        {
            return samples_[(next_ + kCapacity - 1 - offset) % kCapacity];
        }

    public:
        void Reset() noexcept
        {
            ++epoch_;
            count_ = next_ = 0;
        }

        void Append(std::int64_t stamp, double x, double y, double z) noexcept
        {
            const auto rate = std::hypot(x, y, z);
            if (stamp < 0 || !std::isfinite(rate))
            {
                Reset();
                return;
            }
            double angle = 0;
            if (count_)
            {
                const auto& prev = Previous(0);
                const auto dt = stamp - prev.stamp;
                if (dt <= 0 || dt > kMaxGapNs)
                {
                    Reset();
                }
                else
                {
                    angle = prev.angle + prev.rate * (dt * 1e-9);
                }
            }
            samples_[next_] = {stamp, rate, angle};
            next_ = (next_ + 1) % kCapacity;
            if (count_ < kCapacity)
                ++count_;
        }

        std::optional<Motion> At(std::int64_t stamp) const noexcept
        {
            if (!count_ || Previous(0).stamp < stamp)
                return std::nullopt;
            for (unsigned i = 0; i < count_; ++i)
            {
                const auto& point = Previous(i);
                if (point.stamp <= stamp)
                {
                    const double value = point.angle + point.rate * ((stamp - point.stamp) * 1e-9);
                    if (std::isfinite(value))
                        return Motion{epoch_, value};
                    break;
                }
            }
            return std::nullopt;
        }
    };

    // Refresh measurements when a later IMU callback covers an image that
    // arrived early. Never re-anchor the last dispatched frame across a gap.
    void Refresh(const MotionHistory& history) noexcept
    {
        if (latest_.pair)
            latest_.motion = history.At(latest_.stamp_ns);
        if (mid_.pair)
            mid_.motion = history.At(mid_.stamp_ns);
    }

    std::int64_t LatestStampNs() const noexcept { return latest_.stamp_ns; }

    struct Entry
    {
        Ptr pair;
        std::int64_t stamp_ns{};
        Clock::time_point arrival{};
        std::optional<Motion> motion;
    };

    struct Result
    {
        Entry selected;
        Entry retired;
        bool bridge{};
    };

    explicit RotationBridgeQueue(bool enabled = false) : enabled_(enabled) {}

    bool IsReady() const noexcept { return bool(latest_.pair); }

    unsigned Size() const noexcept { return unsigned(IsReady()) + unsigned(bool(mid_.pair)); }

    // At most one old item is displaced per insertion, even when the
    // candidate expires. Take() checks both clocks before dispatching it.
    Entry Push(Entry incoming) noexcept
    {
        if (!incoming.pair || (last_ && incoming.stamp_ns <= *last_) ||
            (IsReady() && incoming.stamp_ns <= latest_.stamp_ns))
            return incoming;
        auto old = std::exchange(latest_, std::move(incoming));
        // The arriving image may lead the latest gyro sample. Retain a
        // covered predecessor provisionally, but require both timestamps
        // to be covered by the same epoch at dispatch.
        if (!enabled_ || !old.pair || !IsComparable(old))
            return old;
        const double step = Delta(old);
        if (step <= 0 || step > kMaxStep ||
            (latest_.motion && (!IsComparable(latest_) || step >= Delta(latest_))))
            return old;
        if (!mid_.pair || !IsComparable(mid_) || HasExpired(mid_, latest_.arrival) ||
            std::abs(step - kTarget) < std::abs(Delta(mid_) - kTarget))
            return std::exchange(mid_, std::move(old));
        return old;
    }

private:
    Clock::time_point first_bridge_at_{};
    bool second_bridge_{};

public:
    Result Take(Clock::time_point now) noexcept
    {
        if (!IsReady())
            return {};
        Result result;
        auto candidate = std::exchange(mid_, Entry{});
        // Dispatch-to-dispatch includes processing and scheduling time. Do not
        // spend a second frame budget if the first recovery was already slow.
        const bool within_budget = !served_bridge_ ||
            (!second_bridge_ && now >= first_bridge_at_ &&
                now - first_bridge_at_ <= std::chrono::milliseconds(40) &&
                now - candidate.arrival <= std::chrono::milliseconds(50));
        result.bridge = enabled_ && within_budget && candidate.pair && IsComparable(candidate) &&
            IsComparable(latest_) && !HasExpired(candidate, now) &&
            latest_.stamp_ns - candidate.stamp_ns <= 170000000 &&
            Delta(latest_) >= (served_bridge_ ? kTarget : kTrigger) &&
            Delta(candidate) >= kMinStep && Delta(candidate) <= kMaxStep &&
            Delta(latest_) - Delta(candidate) >= kMinStep;
        if (result.bridge)
        {
            result.selected = std::move(candidate);
        }
        else
        {
            result.selected = std::exchange(latest_, Entry{});
            result.retired = std::move(candidate);
        }
        last_ = result.selected.stamp_ns;
        anchor_ = result.selected.motion;
        second_bridge_ = served_bridge_ && result.bridge;
        if (result.bridge && !second_bridge_)
            first_bridge_at_ = now;
        served_bridge_ = result.bridge;
        return result;
    }

    std::pair<Entry, Entry> Reset() noexcept
    {
        anchor_.reset();
        last_.reset();
        second_bridge_ = false;
        served_bridge_ = false;
        return {std::exchange(mid_, Entry{}), std::exchange(latest_, Entry{})};
    }

private:
    static constexpr double kDegree = 0.017453292519943295;
    static constexpr double kTarget = 25 * kDegree, kTrigger = 20 * kDegree;
    static constexpr double kMinStep = 5 * kDegree, kMaxStep = 35 * kDegree;

    static bool HasExpired(const Entry& e, Clock::time_point now) noexcept
    {
        return now < e.arrival || now - e.arrival > std::chrono::milliseconds(190);
    }

    bool IsComparable(const Entry& e) const noexcept
    {
        return anchor_ && e.motion && anchor_->epoch == e.motion->epoch &&
            std::isfinite(anchor_->radians) && std::isfinite(e.motion->radians) &&
            e.motion->radians >= anchor_->radians;
    }

    double Delta(const Entry& e) const noexcept { return e.motion->radians - anchor_->radians; }

    bool enabled_, served_bridge_{};
    Entry latest_, mid_;
    std::optional<Motion> anchor_;
    std::optional<std::int64_t> last_;
};
}  // namespace vio

#endif  // ROTATION_BRIDGE_QUEUE_H

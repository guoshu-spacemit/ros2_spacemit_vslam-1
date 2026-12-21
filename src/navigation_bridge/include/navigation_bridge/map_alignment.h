/**
 * @file map_alignment.h
 * @brief Align map poses with the matching local odometry sample by timestamp.
 */
#ifndef MAP_ALIGNMENT_H
#define MAP_ALIGNMENT_H

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <stdexcept>
#include <string>

#include "navigation_bridge/rigid_transform.h"

namespace navigation_bridge
{

// Metadata only. The caller serializes access with the bridge output mutex.
// Only exact same-image pose pairs establish the map correction. The native
// source also gates every new generation on its localization status.
// Every accepted pair replaces the correction, so periodic verified map poses
// keep refining it while the state stays LOCALIZED. The state is for navigation
// consumers: with a retained pose it leaves LOCALIZED only when the local
// odometry itself is known to be broken (tracking stopped or a pose jump).
class MapAlignment
{
public:
    using Clock = std::chrono::steady_clock;
    enum class Source
    {
        kNative,
        kExternal
    };

    // Discontinuity between recent local poses that are at most 100 ms apart.
    struct LocalJump
    {
        std::int64_t timestamp;
        std::int64_t interval_ns;
        double translation_m;
        double rotation_rad;
    };

    MapAlignment(std::size_t capacity, std::chrono::milliseconds maximum_age,
        std::chrono::milliseconds maximum_pair_age = std::chrono::milliseconds::zero(),
        Source source = Source::kNative, bool keep_pose_during_relocalization = false)
        : capacity_(capacity), maximum_age_(maximum_age),
            maximum_pair_age_(maximum_pair_age.count() == 0 ? maximum_age : maximum_pair_age),
            source_(source), keep_pose_during_relocalization_(keep_pose_during_relocalization),
            source_ready_(source == Source::kExternal)
    {
        if (capacity_ < 1U || maximum_age_.count() <= 0 || maximum_pair_age_.count() <= 0)
            throw std::invalid_argument("map alignment limits must be positive");
    }

    // A local pose that moves farther than these limits from the recent local
    // poses is confirmed drift: it invalidates the alignment until a verified
    // map pose of a later image arrives. A zero limit disables that check.
    void EnableLocalJumpDetection(double translation_m, double rotation_rad)
    {
        if (!std::isfinite(translation_m) || !std::isfinite(rotation_rad) || translation_m < 0.0 ||
            rotation_rad < 0.0)
            throw std::invalid_argument("local jump limits must be finite and non-negative");
        jump_translation_m_ = translation_m;
        jump_rotation_rad_ = rotation_rad;
        recent_local_poses_.clear();
    }

    void GetStatus(const std::string& message)
    {
        if (source_ != Source::kNative)
            return;
        const auto end = message.find_first_of(": \t\r\n");
        const auto state = message.substr(0U, end);
        const bool localized = state == "LOCALIZED";
        if (!localized || !source_ready_)
            InvalidateGeneration();
        if (state == "UNLOCALIZED")
            native_alignment_lost_ = true;
        source_ready_ = localized;
    }

    // External map poses must not be paired across changes in the local odom origin.
    // Return true when callers need to publish the invalidated alignment state.
    bool UpdateLocalTrackingMode(const std::string& mode)
    {
        if (source_ != Source::kExternal)
            return false;
        // LOST can mark an SDK reset. The first new pose may be remapped onto
        // the previous one, so a jump detector alone cannot protect the alignment.
        // IMU ONLY still carries a valid pose in the current odometry frame.
        if (mode == "LOST" || mode == "WAIT" || mode == "STOPPED" || mode == "ERROR")
        {
            recent_local_poses_.clear();
            if (!source_ready_)
                return false;
            InvalidateGeneration();
            source_ready_ = false;
            return true;
        }
        // Every label vio/tracking_mode.h reports with a valid pose.
        if (!source_ready_ &&
            (mode == "VO" || mode == "VO - IMU INIT" || mode == "VIO" || mode == "IMU ONLY"))
        {
            // Local DDS samples can still arrive while the tracker is stopped.
            generation_boundary_ = last_local_timestamp_;
            last_global_timestamp_ = generation_boundary_;
            source_ready_ = true;
        }
        return false;
    }

    // Returns false for invalid or repeated local events. An older source stamp
    // never causes a second map->odom publication for an already emitted stamp.
    bool LocalPose(std::int64_t timestamp, const Transform& odom_from_left, Clock::time_point now)
    {
        if (timestamp <= last_local_timestamp_ || !IsFinite(odom_from_left))
            return false;
        last_local_timestamp_ = timestamp;
        if (source_ready_ && DetectLocalJump(timestamp, odom_from_left))
        {
            // Poses up to the jump belong to the broken odometry. Only a map
            // pose of a later image can establish the next alignment.
            InvalidateGeneration();
        }
        if (source_ready_ && timestamp > generation_boundary_)
        {
            local_poses_[timestamp] = {odom_from_left, now};
            Match(timestamp, now);
            Trim(local_poses_);
            Trim(global_poses_);
        }
        return true;
    }

    bool GlobalPose(std::int64_t timestamp, const Transform& map_from_left, Clock::time_point now)
    {
        const auto maximum_pair_age_ns = maximum_pair_age_.count() * 1000000LL;
        if (!source_ready_ || timestamp <= last_global_timestamp_ || !IsFinite(map_from_left) ||
            (last_local_timestamp_ > 0 &&
                (last_local_timestamp_ - timestamp > maximum_pair_age_ns ||
                    timestamp - last_local_timestamp_ > maximum_pair_age_ns)))
            return false;
        last_global_timestamp_ = timestamp;
        global_poses_[timestamp] = {map_from_left, now};
        Match(timestamp, now);
        Trim(global_poses_);
        return true;
    }

    const char* GetState(Clock::time_point now) const
    {
        if (!ever_aligned_ || native_alignment_lost_)
            return "UNLOCALIZED";
        if (keep_pose_during_relocalization_)
        {
            // The navigation state records whether the alignment is established.
            // Each consumer still verifies the freshness of the pose it uses.
            return source_ready_ && generation_aligned_ ? "LOCALIZED" : "UNLOCALIZED";
        }
        if (!source_ready_ || !generation_aligned_ || now < last_match_received_ ||
            now - last_match_received_ > maximum_age_ ||
            last_local_timestamp_ - alignment_source_timestamp_ > maximum_age_.count() * 1000000LL)
            return "STALE";
        return "LOCALIZED";
    }

    const Transform& MapFromOdom() const { return map_from_odom_; }

    std::uint64_t Generation() const { return generation_; }

    std::size_t LocalSize() const { return local_poses_.size(); }

    std::size_t GlobalSize() const { return global_poses_.size(); }

    std::uint64_t LocalJumpCount() const { return local_jump_count_; }

    const LocalJump& LastLocalJump() const { return last_local_jump_; }

private:
    struct Pose
    {
        Transform transform;
        Clock::time_point received;
    };

    struct LocalSample
    {
        std::int64_t timestamp;
        Transform transform;
    };

    static double RotationAngle(const Transform& left, const Transform& right)
    {
        double trace = 0.0;
        for (std::size_t index = 0; index < left.rotation.size(); ++index)
            trace += left.rotation[index] * right.rotation[index];
        return std::acos(std::clamp((trace - 1.0) / 2.0, -1.0, 1.0));
    }

    // Translation is compared with every pose in the window, so a divergence
    // that ramps over several frames is caught as well as a single-frame step.
    // Rotation is compared with the previous image only.
    bool DetectLocalJump(std::int64_t timestamp, const Transform& odom_from_left)
    {
        if (jump_translation_m_ <= 0.0 && jump_rotation_rad_ <= 0.0)
            return false;
        while (!recent_local_poses_.empty() &&
            timestamp - recent_local_poses_.front().timestamp > kLocalJumpWindowNs)
            recent_local_poses_.pop_front();
        bool jumped = false;
        LocalJump jump{timestamp, 0, 0.0, 0.0};
        for (const auto& sample : recent_local_poses_)
        {
            double squared = 0.0;
            for (std::size_t axis = 0; axis < 3U; ++axis)
            {
                const double delta =
                    odom_from_left.translation[axis] - sample.transform.translation[axis];
                squared += delta * delta;
            }
            const double translation = std::sqrt(squared);
            if (translation > jump.translation_m)
            {
                jump.translation_m = translation;
                jump.interval_ns = timestamp - sample.timestamp;
            }
        }
        if (jump_translation_m_ > 0.0 && jump.translation_m > jump_translation_m_)
            jumped = true;
        if (!recent_local_poses_.empty() && jump_rotation_rad_ > 0.0)
        {
            const auto& previous = recent_local_poses_.back();
            jump.rotation_rad = RotationAngle(previous.transform, odom_from_left);
            if (timestamp - previous.timestamp <= kLocalJumpRotationIntervalNs &&
                jump.rotation_rad > jump_rotation_rad_)
            {
                jumped = true;
                jump.interval_ns = timestamp - previous.timestamp;
            }
        }
        if (jumped)
        {
            recent_local_poses_.clear();
            last_local_jump_ = jump;
            ++local_jump_count_;
        }
        recent_local_poses_.push_back({timestamp, odom_from_left});
        return jumped;
    }

    void InvalidateGeneration()
    {
        ++generation_;
        local_poses_.clear();
        global_poses_.clear();
        generation_boundary_ = last_local_timestamp_;
        last_global_timestamp_ = generation_boundary_;
        generation_aligned_ = false;
    }

    static bool IsFinite(const Transform& transform)
    {
        for (double value : transform.rotation)
            if (!std::isfinite(value))
                return false;
        for (double value : transform.translation)
            if (!std::isfinite(value))
                return false;
        return true;
    }

    bool IsFresh(const Pose& pose, Clock::time_point now) const
    {
        return now >= pose.received && now - pose.received <= maximum_pair_age_;
    }

    void Match(std::int64_t timestamp, Clock::time_point now)
    {
        const auto local = local_poses_.find(timestamp);
        const auto global = global_poses_.find(timestamp);
        if (local == local_poses_.end() || global == global_poses_.end())
            return;
        if (timestamp > last_match_timestamp_ && IsFresh(local->second, now) &&
            IsFresh(global->second, now) &&
            last_local_timestamp_ - timestamp <= maximum_pair_age_.count() * 1000000LL)
        {
            map_from_odom_ = Compose(global->second.transform, Inverse(local->second.transform));
            // A verified external pose can arrive seconds after its exposure.
            // Its correction becomes current only when the exact pair is accepted.
            if (source_ == Source::kExternal)
            {
                last_match_received_ = now;
                alignment_source_timestamp_ = last_local_timestamp_;
            }
            else
            {
                last_match_received_ = std::min(local->second.received, global->second.received);
                alignment_source_timestamp_ = timestamp;
            }
            last_match_timestamp_ = timestamp;
            ever_aligned_ = generation_aligned_ = true;
            // A native success status can precede the pose for its new alignment.
            native_alignment_lost_ = false;
        }
        local_poses_.erase(local);
        global_poses_.erase(global);
    }

    void Trim(std::map<std::int64_t, Pose>& poses)
    {
        while (!poses.empty() &&
            (poses.size() > capacity_ ||
                last_local_timestamp_ - poses.begin()->first >
                    maximum_pair_age_.count() * 1000000LL))
            poses.erase(poses.begin());
    }

    static constexpr std::int64_t kLocalJumpWindowNs = 100'000'000;
    // One dropped 60 FPS image still leaves a meaningful rotation comparison.
    static constexpr std::int64_t kLocalJumpRotationIntervalNs = 40'000'000;

    std::size_t capacity_;
    std::chrono::milliseconds maximum_age_;
    std::chrono::milliseconds maximum_pair_age_;
    Source source_;
    bool keep_pose_during_relocalization_;
    bool source_ready_;
    bool native_alignment_lost_{false};
    bool ever_aligned_{false};
    bool generation_aligned_{false};
    std::uint64_t generation_{0U};
    std::int64_t generation_boundary_{0};
    std::int64_t last_local_timestamp_{0};
    std::int64_t last_global_timestamp_{0};
    std::int64_t last_match_timestamp_{0};
    std::int64_t alignment_source_timestamp_{0};
    Clock::time_point last_match_received_{};
    Transform map_from_odom_;
    std::map<std::int64_t, Pose> local_poses_;
    std::map<std::int64_t, Pose> global_poses_;
    double jump_translation_m_{0.0};
    double jump_rotation_rad_{0.0};
    std::deque<LocalSample> recent_local_poses_;
    std::uint64_t local_jump_count_{0U};
    LocalJump last_local_jump_{0, 0, 0.0, 0.0};
};

}  // namespace navigation_bridge

#endif  // MAP_ALIGNMENT_H

// Check exact-stamp map alignment, loss of tracking and recovery across resets.
#include <cassert>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>

#include "navigation_bridge/map_alignment.h"

using navigation_bridge::Compose;
using navigation_bridge::Inverse;
using navigation_bridge::MapAlignment;
using navigation_bridge::Transform;
using std::chrono_literals::operator""s;
using std::chrono_literals::operator""ms;

void ExpectSame(const Transform& actual, const Transform& expected)
{
    for (std::size_t index = 0; index < actual.rotation.size(); ++index)
        assert(std::abs(actual.rotation[index] - expected.rotation[index]) < 1.0e-10);
    for (std::size_t index = 0; index < actual.translation.size(); ++index)
        assert(std::abs(actual.translation[index] - expected.translation[index]) < 1.0e-10);
}

void ExpectState(
    const MapAlignment& alignment, MapAlignment::Clock::time_point now, const char* expected)
{
    assert(std::string(alignment.GetState(now)) == expected);
}

int main()
{
    const auto now = MapAlignment::Clock::now();
    const Transform frozen_map_from_native{{0, -1, 0, 1, 0, 0, 0, 0, 1}, {12, -3, 5}};
    const Transform native_from_left{{1, 0, 0, 0, 0, -1, 0, 1, 0}, {1, 2, 3}};
    const Transform odom_from_vio{{0, 0, 1, -1, 0, 0, 0, -1, 0}, {0, 0, 0}};
    const Transform vio_from_left{{0, 1, 0, -1, 0, 0, 0, 0, 1}, {3, 4, 5}};
    const Transform base_from_left{{0, 0, 1, -1, 0, 0, 0, -1, 0}, {0.28, 0.03, 0.12}};
    const auto odom_from_left = Compose(odom_from_vio, vio_from_left);
    const auto map_from_left = Compose(frozen_map_from_native, native_from_left);
    const auto expected = Compose(map_from_left, Inverse(odom_from_left));

    MapAlignment alignment(3U, 500ms);
    ExpectState(alignment, now, "UNLOCALIZED");
    ExpectSame(alignment.MapFromOdom(), Transform{});
    assert(alignment.LocalPose(1'000'000'000, odom_from_left, now));
    assert(!alignment.GlobalPose(1'000'000'000, map_from_left, now));
    alignment.GetStatus("LOCALIZING: hint is not native success");
    ExpectState(alignment, now, "UNLOCALIZED");
    alignment.GetStatus("LOCALIZED: native success timestamp_ns=1");
    const auto generation = alignment.Generation();
    // A retained pre-success same-stamp pose is not promoted to this epoch.
    assert(!alignment.GlobalPose(1'000'000'000, map_from_left, now));
    assert(alignment.LocalPose(1'020'000'000, odom_from_left, now + 20ms));
    assert(alignment.GlobalPose(1'020'000'000, map_from_left, now + 21ms));
    ExpectState(alignment, now + 21ms, "LOCALIZED");
    ExpectSame(alignment.MapFromOdom(), expected);
    ExpectSame(Compose(alignment.MapFromOdom(), Compose(odom_from_left, Inverse(base_from_left))),
        Compose(map_from_left, Inverse(base_from_left)));
    // A late SLAM arrival updates metadata, but cannot emit a second local event.
    assert(!alignment.LocalPose(1'020'000'000, odom_from_left, now + 22ms));
    assert(!alignment.GlobalPose(1'020'000'000, map_from_left, now + 22ms));
    alignment.GetStatus("LOCALIZED still tracking");
    assert(alignment.Generation() == generation);
    assert(!alignment.UpdateLocalTrackingMode("STOPPED"));
    assert(!alignment.UpdateLocalTrackingMode("LOST"));
    assert(alignment.Generation() == generation);

    // Global-first delivery is paired exactly when its local image arrives.
    Transform corrected_map_from_left = map_from_left;
    corrected_map_from_left.translation[0] += 0.25;
    assert(alignment.GlobalPose(1'040'000'000, corrected_map_from_left, now + 40ms));
    ExpectSame(alignment.MapFromOdom(), expected);
    assert(alignment.LocalPose(1'040'000'000, odom_from_left, now + 41ms));
    const auto corrected = Compose(corrected_map_from_left, Inverse(odom_from_left));
    ExpectSame(alignment.MapFromOdom(), corrected);

    // Source-time and receipt-time freshness are both required. Stale alignment
    // freezes the last correction; local poses continue to be admitted.
    assert(alignment.LocalPose(1'600'000'000, odom_from_left, now + 42ms));
    ExpectState(alignment, now + 42ms, "STALE");
    ExpectSame(alignment.MapFromOdom(), corrected);
    assert(!alignment.GlobalPose(1'050'000'000, map_from_left, now + 43ms));
    alignment.GetStatus("WAITING: session reset");
    ExpectState(alignment, now + 43ms, "STALE");
    ExpectSame(alignment.MapFromOdom(), corrected);
    assert(!alignment.GlobalPose(1'610'000'000, map_from_left, now + 43ms));
    alignment.GetStatus("LOCALIZED: fresh native generation");
    assert(alignment.Generation() != generation);
    assert(!alignment.GlobalPose(1'600'000'000, map_from_left, now + 44ms));
    ExpectState(alignment, now + 44ms, "STALE");
    assert(alignment.GlobalPose(1'620'000'000, map_from_left, now + 45ms));
    assert(alignment.LocalPose(1'620'000'000, odom_from_left, now + 46ms));
    ExpectState(alignment, now + 46ms, "LOCALIZED");
    ExpectSame(alignment.MapFromOdom(), expected);

    // Explicit loss gates navigation until the new generation pairs exact poses.
    alignment.GetStatus("UNLOCALIZED: reference match timeout");
    ExpectState(alignment, now + 47ms, "UNLOCALIZED");
    assert(!alignment.GlobalPose(1'630'000'000, corrected_map_from_left, now + 47ms));
    alignment.GetStatus("WAITING: searching the saved map");
    assert(alignment.LocalPose(1'630'000'000, odom_from_left, now + 48ms));
    ExpectState(alignment, now + 48ms, "UNLOCALIZED");
    alignment.GetStatus("LOCALIZED: coarse global hint accepted");
    ExpectState(alignment, now + 49ms, "UNLOCALIZED");
    assert(!alignment.GlobalPose(1'630'000'000, corrected_map_from_left, now + 49ms));
    assert(alignment.GlobalPose(1'640'000'000, corrected_map_from_left, now + 50ms));
    assert(alignment.LocalPose(1'641'000'000, odom_from_left, now + 51ms));
    ExpectState(alignment, now + 51ms, "UNLOCALIZED");
    ExpectSame(alignment.MapFromOdom(), expected);
    assert(alignment.GlobalPose(1'641'000'000, corrected_map_from_left, now + 52ms));
    ExpectState(alignment, now + 52ms, "LOCALIZED");
    ExpectState(alignment, now + 552ms, "STALE");
    ExpectSame(alignment.MapFromOdom(), corrected);

    // A coarse navigation alignment remains live while native refinement takes seconds.
    MapAlignment two_stage(3U, 500ms);
    two_stage.GetStatus("LOCALIZED: coarse global hint accepted timestamp_ns=1000000000");
    const auto coarse_generation = two_stage.Generation();
    for (std::int64_t elapsed_ms = 0; elapsed_ms <= 33'000; elapsed_ms += 100)
    {
        const auto stamp_ns = 1'000'000'000 + elapsed_ms * 1'000'000;
        const auto received = now + std::chrono::milliseconds(elapsed_ms);
        assert(two_stage.LocalPose(stamp_ns, odom_from_left, received));
        assert(two_stage.GlobalPose(stamp_ns, map_from_left, received + 1ms));
        ExpectState(two_stage, received + 1ms, "LOCALIZED");
    }
    ExpectSame(two_stage.MapFromOdom(), expected);

    // The next complete pair carries the refinement while navigation stays localized.
    two_stage.GetStatus("LOCALIZED: precise native saved-map refinement succeeded");
    assert(two_stage.Generation() == coarse_generation);
    ExpectState(two_stage, now + 33s + 2ms, "LOCALIZED");
    assert(two_stage.GlobalPose(34'100'000'000, corrected_map_from_left, now + 33s + 100ms));
    ExpectSame(two_stage.MapFromOdom(), expected);
    assert(two_stage.LocalPose(34'100'000'000, odom_from_left, now + 33s + 101ms));
    ExpectState(two_stage, now + 33s + 101ms, "LOCALIZED");
    ExpectSame(two_stage.MapFromOdom(), corrected);

    MapAlignment retained(3U, 500ms, 0ms, MapAlignment::Source::kNative, true);
    ExpectState(retained, now, "UNLOCALIZED");
    retained.GetStatus("LOCALIZED: coarse global hint accepted");
    assert(retained.LocalPose(1'000'000'000, odom_from_left, now));
    assert(retained.GlobalPose(1'000'000'000, map_from_left, now + 1ms));
    const auto retained_generation = retained.Generation();
    ExpectState(retained, now + 5s, "LOCALIZED");
    retained.GetStatus("LOCALIZED: refresh requested accept_after_ns=1000000000");
    assert(retained.Generation() == retained_generation);
    assert(retained.LocalPose(6'000'000'000, odom_from_left, now + 5s));
    ExpectState(retained, now + 5s, "LOCALIZED");
    ExpectSame(retained.MapFromOdom(), expected);

    retained.GetStatus("LOCALIZED: refresh accepted coarse global hint");
    assert(retained.GlobalPose(6'000'000'000, corrected_map_from_left, now + 5s + 1ms));
    ExpectState(retained, now + 5s + 1ms, "LOCALIZED");
    assert(retained.Generation() == retained_generation);
    ExpectSame(retained.MapFromOdom(), corrected);

    retained.GetStatus("UNLOCALIZED: VIO pose jump");
    ExpectState(retained, now + 5s + 2ms, "UNLOCALIZED");
    assert(retained.Generation() != retained_generation);
    retained.GetStatus("LOCALIZED: coarse global hint accepted");
    ExpectState(retained, now + 5s + 3ms, "UNLOCALIZED");
    assert(retained.LocalPose(6'100'000'000, odom_from_left, now + 5s + 100ms));
    assert(retained.GlobalPose(6'100'000'000, map_from_left, now + 5s + 101ms));
    ExpectState(retained, now + 5s + 101ms, "LOCALIZED");

    MapAlignment bounded(3U, 500ms);
    bounded.GetStatus("LOCALIZED");
    for (std::int64_t stamp = 1'000'000'000; stamp < 1'100'000'000; stamp += 10'000'000)
        assert(bounded.LocalPose(stamp, odom_from_left, now));
    assert(bounded.LocalSize() == 3U);
    assert(bounded.GlobalPose(1'000'000'000, map_from_left, now));
    ExpectState(bounded, now, "UNLOCALIZED");  // bounded-history miss, no nearest match
    for (std::int64_t stamp = 1'101'000'000; stamp < 1'200'000'000; stamp += 10'000'000)
        assert(bounded.GlobalPose(stamp, map_from_left, now));
    assert(bounded.GlobalSize() == 3U);
    auto invalid = map_from_left;
    invalid.translation[0] = std::numeric_limits<double>::infinity();
    assert(!bounded.GlobalPose(1'210'000'000, invalid, now));
    assert(!bounded.GlobalPose(8'000'000'000, map_from_left, now));  // no future watermark poison
    assert(bounded.GlobalPose(1'220'000'000, map_from_left, now));
    assert(bounded.LocalPose(1'220'000'000, odom_from_left, now + 501ms));
    ExpectState(bounded, now + 501ms, "UNLOCALIZED");  // expired exact pair
    bounded.GetStatus("LOCALIZED_BUT_INVALID");
    assert(!bounded.GlobalPose(1'230'000'000, map_from_left, now + 502ms));

    // External ORB results can resolve a historical exposure without native status.
    MapAlignment external(3U, 500ms, 5s, MapAlignment::Source::kExternal);
    assert(external.LocalPose(1'000'000'000, odom_from_left, now));
    assert(external.LocalPose(4'500'000'000, odom_from_left, now + 3500ms));
    external.GetStatus("FAILED: unrelated native worker");
    ExpectState(external, now + 3500ms, "UNLOCALIZED");
    assert(external.GlobalPose(1'000'000'000, map_from_left, now + 3501ms));
    ExpectState(external, now + 3501ms, "LOCALIZED");
    ExpectSame(external.MapFromOdom(), expected);
    assert(!external.GlobalPose(1'000'000'000, corrected_map_from_left, now + 3502ms));
    ExpectState(external, now + 4001ms, "LOCALIZED");
    ExpectState(external, now + 4002ms, "STALE");
    // Even fresh receipt cannot keep alignment alive across a source-time gap.
    assert(external.LocalPose(5'001'000'000, odom_from_left, now + 3502ms));
    ExpectState(external, now + 3502ms, "STALE");
    ExpectSame(external.MapFromOdom(), expected);

    MapAlignment external_late(3U, 500ms, 5s, MapAlignment::Source::kExternal);
    assert(external_late.LocalPose(1'000'000'000, odom_from_left, now));
    // A nearby but different exposure cannot align, even inside the pairing window.
    assert(external_late.GlobalPose(1'000'000'001, map_from_left, now + 1ms));
    ExpectState(external_late, now + 1ms, "UNLOCALIZED");
    assert(external_late.LocalPose(1'100'000'000, odom_from_left, now + 2ms));
    assert(external_late.GlobalPose(1'100'000'000, map_from_left, now + 5003ms));
    ExpectState(external_late, now + 5003ms, "UNLOCALIZED");
    ExpectSame(external_late.MapFromOdom(), Transform{});

    MapAlignment external_restart(4U, 500ms, 5s, MapAlignment::Source::kExternal);
    assert(external_restart.LocalPose(2'000'000'000, odom_from_left, now));
    assert(external_restart.GlobalPose(2'000'000'000, map_from_left, now));
    ExpectState(external_restart, now, "LOCALIZED");
    assert(external_restart.GlobalPose(2'040'000'000, map_from_left, now + 1ms));
    const auto old_generation = external_restart.Generation();
    assert(external_restart.UpdateLocalTrackingMode("STOPPED"));
    assert(external_restart.Generation() == old_generation + 1);
    assert(!external_restart.UpdateLocalTrackingMode("WAIT"));
    assert(external_restart.LocalSize() == 0 && external_restart.GlobalSize() == 0);
    ExpectState(external_restart, now + 2ms, "STALE");
    assert(external_restart.LocalPose(2'020'000'000, odom_from_left, now + 3ms));
    assert(!external_restart.GlobalPose(2'040'000'000, map_from_left, now + 3ms));
    assert(!external_restart.UpdateLocalTrackingMode("VO - IMU INIT"));
    assert(!external_restart.GlobalPose(2'020'000'000, map_from_left, now + 4ms));
    auto reset_odom_from_left = odom_from_left;
    reset_odom_from_left.translation[0] += 3.0;
    assert(external_restart.LocalPose(2'040'000'000, reset_odom_from_left, now + 5ms));
    ExpectState(external_restart, now + 5ms, "STALE");
    assert(external_restart.GlobalPose(2'040'000'000, map_from_left, now + 6ms));
    ExpectState(external_restart, now + 6ms, "LOCALIZED");
    ExpectSame(
        external_restart.MapFromOdom(), Compose(map_from_left, Inverse(reset_odom_from_left)));
    assert(external_restart.UpdateLocalTrackingMode("ERROR"));
    ExpectState(external_restart, now + 7ms, "STALE");

    MapAlignment startup_only(4U, 500ms, 5s, MapAlignment::Source::kExternal, true);
    assert(startup_only.LocalPose(2'000'000'000, odom_from_left, now));
    assert(startup_only.GlobalPose(2'000'000'000, map_from_left, now + 1ms));
    ExpectState(startup_only, now + 1ms, "LOCALIZED");
    assert(startup_only.LocalPose(12'000'000'000, odom_from_left, now + 10s));
    ExpectState(startup_only, now + 10s, "LOCALIZED");
    ExpectSame(startup_only.MapFromOdom(), expected);
    assert(startup_only.UpdateLocalTrackingMode("WAIT"));
    ExpectState(startup_only, now + 10s, "UNLOCALIZED");
    assert(!startup_only.UpdateLocalTrackingMode("VIO"));
    assert(!startup_only.GlobalPose(12'000'000'000, map_from_left, now + 10s));
    assert(startup_only.LocalPose(12'020'000'000, reset_odom_from_left, now + 10s + 20ms));
    assert(startup_only.GlobalPose(12'020'000'000, map_from_left, now + 10s + 21ms));
    ExpectState(startup_only, now + 10s + 21ms, "LOCALIZED");
    ExpectSame(startup_only.MapFromOdom(), Compose(map_from_left, Inverse(reset_odom_from_left)));

    // The tracker may resume with an inertial pose before visual fusion.
    MapAlignment inertial_resume(4U, 500ms, 5s, MapAlignment::Source::kExternal, true);
    assert(inertial_resume.LocalPose(2'000'000'000, odom_from_left, now));
    assert(inertial_resume.GlobalPose(2'000'000'000, map_from_left, now));
    assert(inertial_resume.UpdateLocalTrackingMode("WAIT"));
    assert(!inertial_resume.UpdateLocalTrackingMode("LOST"));
    assert(inertial_resume.LocalPose(2'020'000'000, reset_odom_from_left, now + 1ms));
    assert(!inertial_resume.GlobalPose(2'020'000'000, map_from_left, now + 2ms));
    assert(!inertial_resume.UpdateLocalTrackingMode("IMU ONLY"));
    assert(inertial_resume.LocalPose(2'040'000'000, reset_odom_from_left, now + 3ms));
    assert(inertial_resume.GlobalPose(2'040'000'000, map_from_left, now + 4ms));
    ExpectState(inertial_resume, now + 4ms, "LOCALIZED");
    ExpectSame(
        inertial_resume.MapFromOdom(), Compose(map_from_left, Inverse(reset_odom_from_left)));

    // IMU-only poses still belong to this odometry origin. After LOST the
    // tracker can restart at the same coordinates, hiding the reset from jump detection.
    MapAlignment lost(4U, 500ms, 5s, MapAlignment::Source::kExternal, true);
    lost.EnableLocalJumpDetection(0.5, 0.0);
    assert(lost.LocalPose(3'000'000'000, odom_from_left, now));
    assert(lost.GlobalPose(3'000'000'000, map_from_left, now));
    const auto aligned_generation = lost.Generation();
    assert(!lost.UpdateLocalTrackingMode("IMU ONLY"));
    assert(lost.LocalPose(3'020'000'000, odom_from_left, now + 20ms));
    ExpectState(lost, now + 20ms, "LOCALIZED");
    assert(lost.Generation() == aligned_generation);
    assert(lost.GlobalPose(3'080'000'000, map_from_left, now + 80ms));
    assert(lost.UpdateLocalTrackingMode("LOST"));
    assert(!lost.UpdateLocalTrackingMode("LOST"));
    assert(lost.Generation() == aligned_generation + 1);
    assert(lost.LocalSize() == 0 && lost.GlobalSize() == 0);
    ExpectState(lost, now + 81ms, "UNLOCALIZED");

    // A delayed local sample while LOST cannot later pair with its global result.
    assert(lost.LocalPose(3'040'000'000, odom_from_left, now + 82ms));
    assert(!lost.GlobalPose(3'040'000'000, map_from_left, now + 83ms));
    assert(!lost.UpdateLocalTrackingMode("VIO"));
    assert(!lost.GlobalPose(3'040'000'000, map_from_left, now + 84ms));
    assert(lost.LocalPose(3'080'000'000, odom_from_left, now + 85ms));
    ExpectState(lost, now + 85ms, "UNLOCALIZED");
    assert(lost.GlobalPose(3'080'000'001, corrected_map_from_left, now + 86ms));
    ExpectState(lost, now + 86ms, "UNLOCALIZED");
    assert(lost.LocalPose(3'100'000'000, odom_from_left, now + 100ms));
    assert(lost.GlobalPose(3'100'000'000, corrected_map_from_left, now + 101ms));
    ExpectState(lost, now + 101ms, "LOCALIZED");
    ExpectSame(lost.MapFromOdom(), corrected);

    // A retained external alignment is refined by every verified pose and only
    // a VIO pose jump (or stopped tracking) makes navigation UNLOCALIZED.
    MapAlignment drifting(64U, 8000ms, 4000ms, MapAlignment::Source::kExternal, true);
    drifting.EnableLocalJumpDetection(0.5, 10.0 * std::acos(-1.0) / 180.0);
    const std::int64_t frame_ns = 16'666'667;
    std::int64_t stamp = 1'000'000'000;
    auto received = now;
    auto moving = odom_from_left;
    const auto advance = [&](double step_m)
    {
        stamp += frame_ns;
        received += 16ms;
        moving.translation[0] += step_m;
        assert(drifting.LocalPose(stamp, moving, received));
    };
    for (int frame = 0; frame < 30; ++frame)
        advance(0.05);  // 3 m/s
    assert(drifting.GlobalPose(stamp, map_from_left, received));
    ExpectState(drifting, received, "LOCALIZED");
    const auto drift_generation = drifting.Generation();
    ExpectSame(drifting.MapFromOdom(), Compose(map_from_left, Inverse(moving)));
    assert(drifting.LocalJumpCount() == 0U);

    // No verified pose for a long time is not a loss of localization.
    stamp += 60'000'000'000;
    received += 60s;
    assert(drifting.LocalPose(stamp, moving, received));
    ExpectState(drifting, received, "LOCALIZED");
    for (int frame = 0; frame < 30; ++frame)
        advance(0.05);
    // Each later verified pose replaces the correction while LOCALIZED.
    assert(drifting.GlobalPose(stamp, corrected_map_from_left, received));
    ExpectState(drifting, received, "LOCALIZED");
    assert(drifting.Generation() == drift_generation);
    ExpectSame(drifting.MapFromOdom(), Compose(corrected_map_from_left, Inverse(moving)));
    assert(drifting.LocalJumpCount() == 0U);

    // A divergence ramping over several images exceeds the 100 ms limit.
    const auto before_ramp = stamp;
    int ramp_frames = 0;
    while (drifting.LocalJumpCount() == 0U)
    {
        advance(0.15);  // 9 m/s
        assert(++ramp_frames < 8);
    }
    assert(ramp_frames > 1);
    ExpectState(drifting, received, "UNLOCALIZED");
    assert(drifting.Generation() == drift_generation + 1);
    assert(drifting.LastLocalJump().translation_m > 0.5);
    assert(drifting.LocalSize() == 0U && drifting.GlobalSize() == 0U);
    // A verified pose of an image before the jump cannot re-anchor.
    assert(!drifting.GlobalPose(before_ramp, map_from_left, received));
    assert(!drifting.GlobalPose(stamp, map_from_left, received));
    ExpectState(drifting, received, "UNLOCALIZED");
    advance(0.05);
    assert(drifting.GlobalPose(stamp, map_from_left, received));
    ExpectState(drifting, received, "LOCALIZED");
    ExpectSame(drifting.MapFromOdom(), Compose(map_from_left, Inverse(moving)));

    // A single-image translation step.
    advance(2.0);
    assert(drifting.LocalJumpCount() == 2U);
    ExpectState(drifting, received, "UNLOCALIZED");
    advance(0.05);
    assert(drifting.GlobalPose(stamp, map_from_left, received));
    ExpectState(drifting, received, "LOCALIZED");

    // A fast but continuous turn stays localized; a rotation step does not.
    const auto turn = [&](double degrees)
    {
        const double angle = degrees * std::acos(-1.0) / 180.0;
        const Transform yaw{
            {std::cos(angle), -std::sin(angle), 0, std::sin(angle), std::cos(angle), 0, 0, 0, 1},
            {0, 0, 0}};
        moving.rotation = Compose(moving, yaw).rotation;
    };
    for (int frame = 0; frame < 30; ++frame)
    {
        turn(5.0);  // 300 deg/s
        advance(0.0);
    }
    assert(drifting.LocalJumpCount() == 2U);
    ExpectState(drifting, received, "LOCALIZED");
    turn(25.0);
    advance(0.0);
    assert(drifting.LocalJumpCount() == 3U);
    ExpectState(drifting, received, "UNLOCALIZED");

    // Without limits the same motion is never classified.
    MapAlignment unchecked(8U, 8000ms, 4000ms, MapAlignment::Source::kExternal, true);
    assert(unchecked.LocalPose(1'000'000'000, odom_from_left, now));
    assert(unchecked.GlobalPose(1'000'000'000, map_from_left, now));
    assert(unchecked.LocalPose(1'016'000'000, reset_odom_from_left, now + 16ms));
    ExpectState(unchecked, now + 16ms, "LOCALIZED");
    assert(unchecked.LocalJumpCount() == 0U);
}

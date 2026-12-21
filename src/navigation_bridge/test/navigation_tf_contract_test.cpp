// Verify ownership and frame consistency of navigation transforms.
#include <cassert>
#include <cmath>
#include <string>

#include "navigation_bridge/navigation_tf_contract.h"
#include "navigation_bridge/rigid_transform.h"

using navigation_bridge::Compose;
using navigation_bridge::Inverse;
using navigation_bridge::SensorTfPose;
using navigation_bridge::Transform;
using navigation_bridge::ValidateLeftCameraFrame;

void ExpectSameTransform(const Transform& actual, const Transform& expected)
{
    for (std::size_t index = 0; index < actual.rotation.size(); ++index)
        assert(std::abs(actual.rotation[index] - expected.rotation[index]) < 1.0e-12);
    for (std::size_t index = 0; index < actual.translation.size(); ++index)
        assert(std::abs(actual.translation[index] - expected.translation[index]) < 1.0e-12);
}

int main()
{
    // Real optical-to-base axis conversion, nonzero mounting offset, and a
    // rectified depth camera whose origin and orientation differ from raw left.
    const Transform base_from_left{{0, 0, 1, -1, 0, 0, 0, -1, 0}, {0.28, 0.03, 0.12}};
    const Transform left_from_depth{{0, 0, 1, 0, 1, 0, -1, 0, 0}, {0.04, -0.02, 0.01}};
    const Transform expected_base_from_depth{{-1, 0, 0, 0, 0, -1, 0, -1, 0}, {0.29, -0.01, 0.14}};
    const Transform world_from_native{{0, -1, 0, 1, 0, 0, 0, 0, 1}, {12, -3, 5}};
    const Transform native_from_left{{1, 0, 0, 0, 0, -1, 0, 1, 0}, {1, 2, 3}};
    const Transform world_from_left = Compose(world_from_native, native_from_left);
    const Transform world_from_base = Compose(world_from_left, Inverse(base_from_left));
    const Transform world_from_depth = Compose(world_from_left, left_from_depth);

    // Legacy TF and SHM remain in world. Changing only the TF parent must not
    // modify the world pose retained in SHM or add the mounting offset twice.
    const Transform saved_world_from_depth = world_from_depth;
    ExpectSameTransform(
        SensorTfPose(false, world_from_depth, base_from_left, left_from_depth), world_from_depth);
    const Transform base_from_depth =
        SensorTfPose(true, world_from_depth, base_from_left, left_from_depth);
    ExpectSameTransform(base_from_depth, expected_base_from_depth);
    ExpectSameTransform(Compose(world_from_base, base_from_depth), world_from_depth);
    ExpectSameTransform(world_from_depth, saved_world_from_depth);

    // Global native-map rotation/translation must never leak into the local
    // base-to-depth extrinsic; it is independent of localization corrections.
    const Transform unrelated_world{{0, 1, 0, -1, 0, 0, 0, 0, 1}, {-90, 71, 4}};
    ExpectSameTransform(SensorTfPose(true, unrelated_world, base_from_left, left_from_depth),
        expected_base_from_depth);
    ExpectSameTransform(Compose(base_from_left, Inverse(base_from_left)), Transform{});
    ExpectSameTransform(Compose(Inverse(world_from_native), world_from_native), Transform{});

    // Attaching the SDK's raw left->right branch uses the physical mount once.
    // Its nonzero translation and optical-axis rotation must reproduce the
    // original image pose, independently of world basis or global correction.
    const Transform left_from_right{{1, 0, 0, 0, 1, 0, 0, 0, 1}, {0.12, 0, 0}};
    ExpectSameTransform(Compose(world_from_base, base_from_left), world_from_left);
    ExpectSameTransform(Compose(Compose(world_from_base, base_from_left), left_from_right),
        Compose(world_from_left, left_from_right));
    ExpectSameTransform(Compose(base_from_left, Inverse(base_from_left)), Transform{});

    const std::initializer_list<std::string> occupied{
        "map", "native_map", "odom", "base_link", "depth_camera_frame", "vio_world", "camera_rig"};
    ValidateLeftCameraFrame("", occupied);  // Opt-in stays disabled for legacy entry points.
    ValidateLeftCameraFrame("camera_left_optical_frame", occupied);
    for (const auto& name : occupied)
    {
        bool rejected = false;
        try
        {
            ValidateLeftCameraFrame(name, occupied);
        }
        catch (const std::invalid_argument&)
        {
            rejected = true;
        }
        assert(rejected);  // Never give an existing child or ancestor another parent.
    }
}

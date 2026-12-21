/**
 * @file stereo_frame_layout_test.cpp
 * @brief Check logical stereo views without ROS, a V2D device or a camera.
 */
#include "stereo_frame_layout.h"

#include <stdexcept>
#include <string>

#include "camera_mpp_config.h"

namespace
{

using camera_io::detail::BridgeConfig;
using camera_io::detail::ConfigureStereoLayout;

constexpr int kWidth = 4000;
constexpr int kHeight = 1200;
constexpr int kEyeWidth = 1920;
constexpr int kFirstX = 160;
constexpr int kSecondX = 2080;

void Require(bool result, const char* message)
{
    if (!result)
        throw std::runtime_error(message);
}

BridgeConfig MakeUsbCamera()
{
    BridgeConfig camera;
    camera.width = kWidth;
    camera.height = kHeight;
    camera.full_enabled = true;
    camera.full.crop = {0, 0, kWidth, kHeight};
    camera.metadata_region = {0, 0, kFirstX, 768};
    camera.left.crop = {kFirstX, 0, kEyeWidth, kHeight};
    camera.right.crop = {kSecondX, 0, kEyeWidth, kHeight};
    camera.left.topic = "cam0";
    camera.right.topic = "cam1";
    camera.left.frame_id = "left_optical";
    camera.right.frame_id = "right_optical";
    camera.left.output_width = camera.right.output_width = 640;
    camera.left.output_height = camera.right.output_height = 400;
    return camera;
}

void CheckViews(const BridgeConfig& camera, bool left_first)
{
    const auto& left = camera.left.crop;
    const auto& right = camera.right.crop;
    Require(
        left.x == (left_first ? kFirstX : kSecondX) && right.x == (left_first ? kSecondX : kFirstX),
        "wrong source offsets");
    for (const auto& crop : {left, right})
        Require(crop.y == 0 && crop.width == kEyeWidth && crop.height == kHeight,
            "eye must use full resolution");
    const auto& full = camera.full.crop;
    Require(full.x == 0 && full.y == 0 && full.width == kWidth && full.height == kHeight,
        "full image geometry changed");
    Require(camera.metadata_region.x == 0 && camera.metadata_region.width == kFirstX,
        "metadata region moved");
}

void TestStereoAndReplay()
{
    for (const bool full_enabled : {false, true})
    {
        auto camera = MakeUsbCamera();
        camera.full_enabled = full_enabled;
        ConfigureStereoLayout(camera, "config");
        CheckViews(camera, true);
        for (const bool left_first : {false, true})
        {
            const auto* side = left_first ? "left" : "right";
            // A saved snapshot may already contain the requested layout.
            for (const auto* selection : {side, side, "config"})
            {
                ConfigureStereoLayout(camera, selection);
                CheckViews(camera, left_first);
                Require(camera.left.topic == "cam0" && camera.right.topic == "cam1" &&
                        camera.left.frame_id == "left_optical" &&
                        camera.right.frame_id == "right_optical",
                    "topic or optical frame changed");
                Require(camera.left.output_width == 640 && camera.left.output_height == 400 &&
                        camera.right.output_width == 640 && camera.right.output_height == 400,
                    "VIO output size changed");
            }
        }
    }
}

void TestFullOnly()
{
    auto camera = MakeUsbCamera();
    camera.full_only = true;
    camera.left = {};
    camera.right = {};
    ConfigureStereoLayout(camera, "config");
    CheckViews(camera, false);
    ConfigureStereoLayout(camera, "left");
    CheckViews(camera, true);

    BridgeConfig quad;
    quad.width = 1088;
    quad.height = 5120;
    quad.full_only = true;
    quad.full_enabled = true;
    ConfigureStereoLayout(quad, "config");
    Require(quad.left.crop.width == 0 && quad.right.crop.width == 0, "quad layout changed");
}

void RequireRejected(BridgeConfig camera, const std::string& side)
{
    try
    {
        ConfigureStereoLayout(camera, side);
    }
    catch (const std::invalid_argument&)
    {
        return;
    }
    throw std::runtime_error("invalid stereo layout accepted");
}

void TestInvalidLayout()
{
    auto camera = MakeUsbCamera();
    RequireRejected(camera, "auto");
    camera.right.crop.x = camera.left.crop.x;
    RequireRejected(camera, "config");
    camera.right.crop.x = kSecondX;
    camera.left.crop.width = kEyeWidth - 2;
    RequireRejected(camera, "right");
}

}  // namespace

int main()
{
    TestStereoAndReplay();
    TestFullOnly();
    TestInvalidLayout();
    return 0;
}

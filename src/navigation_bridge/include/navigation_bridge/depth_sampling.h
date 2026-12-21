// Types and interface for projecting fixed and adaptive navigation depth samples.
#ifndef DEPTH_SAMPLING_H
#define DEPTH_SAMPLING_H

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "navigation_bridge/navigation_shm.h"

namespace navigation_bridge
{

struct DepthImageView
{
    const std::uint8_t* data{nullptr};
    std::uint32_t width{0U};
    std::uint32_t height{0U};
    std::uint32_t stride_bytes{0U};
    double fx{0.0};
    double fy{0.0};
    double cx{0.0};
    double cy{0.0};
};

struct DepthSamplingOptions
{
    int skip_pixel{4};
    bool adaptive_edges{true};
    double minimum_depth_m{0.3};
    double maximum_depth_m{5.0};
    double maximum_ray_length_m{5.0};
    bool emit_clear_rays{true};
    double depth_jump_absolute_m{0.10};
    double depth_jump_relative{0.02};
    std::size_t point_capacity{uav_navigation_shm::kMaxPoints};
    bool reject_flying_pixels{false};
    double flying_pixel_depth_tolerance_m{0.06};
    double flying_pixel_depth_tolerance_relative{0.03};
};

struct DepthSamplingStats
{
    std::size_t baseline_points{0U};
    std::size_t extra_candidates{0U};
    std::size_t extra_points{0U};
    std::size_t budget_rejected_extra_points{0U};
    std::size_t rejected_flying_pixels{0U};
};

// Returns whether the depth limits, grid stride and jump thresholds are usable.
bool IsValidDepthSamplingOptions(const DepthSamplingOptions& options);

// Keep one sampler per depth stream or worker to reuse its calibrated rays.
class DepthSampler
{
public:
    std::vector<uav_navigation_shm::PointXYZ> Sample(const DepthImageView& image,
        const DepthSamplingOptions& options, DepthSamplingStats* statistics = nullptr);

private:
    void UpdateProjection(const DepthImageView& image);

    std::array<double, 4> intrinsics_{};
    std::vector<float> x_coefficients_;
    std::vector<float> y_coefficients_;
};

// Projects a read-only, stride-padded float depth image into camera-frame XYZ.
// Rejected flying pixels contribute neither points nor clearing rays.
// The caller must keep the image synchronized and readable throughout this call.
// Throws if the image, options or fixed-grid point budget are invalid.
std::vector<uav_navigation_shm::PointXYZ> SampleDepthPoints(const DepthImageView& image,
    const DepthSamplingOptions& options, DepthSamplingStats* statistics = nullptr);

}  // namespace navigation_bridge

#endif  // DEPTH_SAMPLING_H

// Project fixed-grid depth and preserve additional near-side obstacle edges.
#include "navigation_bridge/depth_sampling.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace navigation_bridge
{

bool IsValidDepthSamplingOptions(const DepthSamplingOptions& options)
{
    return options.skip_pixel >= 1 && std::isfinite(options.minimum_depth_m) &&
        options.minimum_depth_m > 0.0 && std::isfinite(options.maximum_depth_m) &&
        options.maximum_depth_m > options.minimum_depth_m &&
        std::isfinite(options.maximum_ray_length_m) && options.maximum_ray_length_m > 0.0 &&
        std::isfinite(options.depth_jump_absolute_m) && options.depth_jump_absolute_m >= 0.0 &&
        std::isfinite(options.depth_jump_relative) && options.depth_jump_relative >= 0.0 &&
        std::isfinite(options.flying_pixel_depth_tolerance_m) &&
        options.flying_pixel_depth_tolerance_m >= 0.0 &&
        std::isfinite(options.flying_pixel_depth_tolerance_relative) &&
        options.flying_pixel_depth_tolerance_relative >= 0.0 &&
        std::isfinite(options.flying_pixel_depth_tolerance_m +
            options.flying_pixel_depth_tolerance_relative * options.maximum_depth_m);
}

void DepthSampler::UpdateProjection(const DepthImageView& image)
{
    const std::array<double, 4> intrinsics{image.fx, image.fy, image.cx, image.cy};
    if (x_coefficients_.size() == image.width && y_coefficients_.size() == image.height &&
        intrinsics_ == intrinsics)
        return;

    const float fx = static_cast<float>(image.fx);
    const float fy = static_cast<float>(image.fy);
    const float cx = static_cast<float>(image.cx);
    const float cy = static_cast<float>(image.cy);
    if (!std::isfinite(fx) || !std::isfinite(fy) || !std::isfinite(cx) || !std::isfinite(cy) ||
        fx <= 0.0F || fy <= 0.0F)
        throw std::invalid_argument("navigation projection intrinsics exceed float range");

    x_coefficients_.resize(image.width);
    y_coefficients_.resize(image.height);
    for (std::size_t u = 0; u < x_coefficients_.size(); ++u)
        x_coefficients_[u] = (static_cast<float>(u) - cx) / fx;
    for (std::size_t v = 0; v < y_coefficients_.size(); ++v)
        y_coefficients_[v] = (static_cast<float>(v) - cy) / fy;
    intrinsics_ = intrinsics;
}

std::vector<uav_navigation_shm::PointXYZ> DepthSampler::Sample(const DepthImageView& image,
    const DepthSamplingOptions& options, DepthSamplingStats* statistics)
{
    if (image.data == nullptr || image.width == 0U || image.height == 0U ||
        image.stride_bytes % sizeof(float) != 0U ||
        image.stride_bytes < static_cast<std::uint64_t>(image.width) * sizeof(float) ||
        !std::isfinite(image.fx) || !std::isfinite(image.fy) || !std::isfinite(image.cx) ||
        !std::isfinite(image.cy) || image.fx <= 0.0 || image.fy <= 0.0 ||
        !IsValidDepthSamplingOptions(options))
    {
        throw std::invalid_argument("invalid navigation depth sampling geometry or options");
    }

    const std::size_t width = image.width;
    const std::size_t height = image.height;
    const std::size_t skip = static_cast<std::size_t>(options.skip_pixel);
    const std::size_t baseline_capacity =
        ((width + skip - 1U) / skip) * ((height + skip - 1U) / skip);
    if (baseline_capacity > options.point_capacity)
    {
        throw std::length_error("navigation sampling grid exceeds SHM point capacity");
    }
    UpdateProjection(image);
    const float minimum_depth = static_cast<float>(options.minimum_depth_m);
    const float maximum_depth = static_cast<float>(options.maximum_depth_m);
    const auto row_at = [&image](std::size_t row)
    { return reinterpret_cast<const float*>(image.data + row * image.stride_bytes); };
    const auto observed_depth = [minimum_depth, maximum_depth](float depth)
    {
        return std::isfinite(depth) && depth > 0.0F && depth >= minimum_depth &&
            depth <= maximum_depth;
    };
    DepthSamplingStats stats;
    const auto has_four_neighbors = [width, height](std::size_t u, std::size_t v)
    { return u > 0U && v > 0U && u + 1U < width && v + 1U < height; };
    const auto reject_flying_pixel = [&](std::size_t u, std::size_t v, float depth)
    {
        if (!options.reject_flying_pixels)
            return false;
        // Match the TSDF replay's four-neighbor support test on the original depth plane.
        if (has_four_neighbors(u, v))
        {
            constexpr int kMinimumSupport = 2;
            const double tolerance = options.flying_pixel_depth_tolerance_m +
                options.flying_pixel_depth_tolerance_relative * depth;
            const auto supports_center = [depth, tolerance](float neighbor)
            { return std::abs(static_cast<double>(neighbor) - depth) <= tolerance; };
            const float* row = row_at(v);
            const int support = static_cast<int>(supports_center(row[u - 1U])) +
                static_cast<int>(supports_center(row[u + 1U])) +
                static_cast<int>(supports_center(row_at(v - 1U)[u])) +
                static_cast<int>(supports_center(row_at(v + 1U)[u]));
            if (support >= kMinimumSupport)
                return false;
        }
        ++stats.rejected_flying_pixels;
        return true;
    };

    struct ExtraPixel
    {
        std::size_t index;
        float depth;
    };

    const auto nearer = [](const ExtraPixel& left, const ExtraPixel& right)
    { return left.depth < right.depth || (left.depth == right.depth && left.index < right.index); };
    std::vector<ExtraPixel> extras;
    if (options.adaptive_edges)
    {
        // Reserve the complete original sampling grid, including invalid-depth
        // clear rays. Optional edge points never displace a baseline sample.
        const std::size_t extra_budget = options.point_capacity - baseline_capacity;
        const std::size_t tile_count = ((width + 1U) / 2U) * ((height + 1U) / 2U);
        extras.reserve(std::min(tile_count, extra_budget));
        bool heap_built = false;
        const double maximum_range_squared =
            options.maximum_ray_length_m * options.maximum_ray_length_m;
        for (std::size_t tile_v = 0U; tile_v < height; tile_v += 2U)
        {
            for (std::size_t tile_u = 0U; tile_u < width; tile_u += 2U)
            {
                ExtraPixel candidate{0U, 0.0F};
                bool have_candidate = false;
                for (std::size_t v = tile_v; v < std::min(tile_v + 2U, height); ++v)
                {
                    const float* row = row_at(v);
                    for (std::size_t u = tile_u; u < std::min(tile_u + 2U, width); ++u)
                    {
                        const float depth = row[u];
                        if ((v % skip == 0U && u % skip == 0U) || !observed_depth(depth))
                            continue;
                        const double jump =
                            options.depth_jump_absolute_m + options.depth_jump_relative * depth;
                        const auto farther = [depth, jump](float neighbor)
                        {
                            return std::isfinite(neighbor) &&
                                static_cast<double>(neighbor) - depth > jump;
                        };
                        // Inspect raw neighbors across tile boundaries to find near-side edges.
                        const bool foreground = (u > 0U && farther(row[u - 1U])) ||
                            (u + 1U < width && farther(row[u + 1U])) ||
                            (v > 0U && farther(row_at(v - 1U)[u])) ||
                            (v + 1U < height && farther(row_at(v + 1U)[u]));
                        if (!foreground)
                            continue;
                        const float x = x_coefficients_[u] * depth;
                        const float y = y_coefficients_[v] * depth;
                        const double range_squared = static_cast<double>(x) * x +
                            static_cast<double>(y) * y + static_cast<double>(depth) * depth;
                        if (range_squared > maximum_range_squared)
                            continue;
                        if (reject_flying_pixel(u, v, depth))
                            continue;
                        const ExtraPixel pixel{v * width + u, depth};
                        if (!have_candidate || nearer(pixel, candidate))
                        {
                            candidate = pixel;
                            have_candidate = true;
                        }
                    }
                }
                if (!have_candidate)
                    continue;
                ++stats.extra_candidates;
                if (extras.size() < extra_budget)
                {
                    extras.push_back(candidate);
                }
                else if (extra_budget > 0U)
                {
                    // Larger input images keep the nearest optional samples
                    // within the remaining budget, with raster-order tie breaks.
                    if (!heap_built)
                    {
                        std::make_heap(extras.begin(), extras.end(), nearer);
                        heap_built = true;
                    }
                    if (nearer(candidate, extras.front()))
                    {
                        std::pop_heap(extras.begin(), extras.end(), nearer);
                        extras.back() = candidate;
                        std::push_heap(extras.begin(), extras.end(), nearer);
                    }
                }
            }
        }
        std::sort(extras.begin(), extras.end(), [](const ExtraPixel& left, const ExtraPixel& right)
            { return left.index < right.index; });
    }

    stats.extra_points = extras.size();
    stats.budget_rejected_extra_points = stats.extra_candidates - stats.extra_points;
    std::vector<uav_navigation_shm::PointXYZ> points;
    points.reserve(baseline_capacity + extras.size());
    const auto append_point = [&](std::size_t u, std::size_t v, float depth)
    { points.push_back({x_coefficients_[u] * depth, y_coefficients_[v] * depth, depth}); };
    auto extra = extras.begin();
    const auto append_extras_before = [&](std::size_t limit)
    {
        while (extra != extras.end() && extra->index < limit)
        {
            append_point(extra->index % width, extra->index / width, extra->depth);
            ++extra;
        }
    };
    for (std::size_t v = 0U; v < height; v += skip)
    {
        const float* row = row_at(v);
        for (std::size_t u = 0U; u < width; u += skip)
        {
            append_extras_before(v * width + u);
            float depth = row[u];
            if (!std::isfinite(depth) || depth <= 0.0F || depth > maximum_depth)
            {
                if (!options.emit_clear_rays ||
                    (options.reject_flying_pixels && !has_four_neighbors(u, v)))
                    continue;
                depth = static_cast<float>(options.maximum_ray_length_m + 0.1);
            }
            else if (depth < minimum_depth)
            {
                continue;
            }
            else if (reject_flying_pixel(u, v, depth))
            {
                continue;
            }
            append_point(u, v, depth);
            ++stats.baseline_points;
        }
    }
    append_extras_before(width * height);
    if (statistics != nullptr)
        *statistics = stats;
    return points;
}

std::vector<uav_navigation_shm::PointXYZ> SampleDepthPoints(const DepthImageView& image,
    const DepthSamplingOptions& options, DepthSamplingStats* statistics)
{
    return DepthSampler{}.Sample(image, options, statistics);
}

}  // namespace navigation_bridge

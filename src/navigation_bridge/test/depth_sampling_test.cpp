// Verify fixed and adaptive depth projection and the shared-memory point budget.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "navigation_bridge/depth_sampling.h"

using navigation_bridge::DepthImageView;
using navigation_bridge::DepthSampler;
using navigation_bridge::DepthSamplingOptions;
using navigation_bridge::DepthSamplingStats;
using navigation_bridge::SampleDepthPoints;
using uav_navigation_shm::PointXYZ;

namespace
{

struct Image
{
    Image(std::uint32_t width, std::uint32_t height, std::uint32_t padding = 0U)
        : row_floats(width + padding), pixels(row_floats * height, 3.0F)
    {
        view = {reinterpret_cast<const std::uint8_t*>(pixels.data()), width, height,
            row_floats * static_cast<std::uint32_t>(sizeof(float)), 100.0, 100.0, 0.0, 0.0};
    }

    float& GetPixel(std::size_t u, std::size_t v) { return pixels[v * row_floats + u]; }

    std::uint32_t row_floats;
    std::vector<float> pixels;
    DepthImageView view;
};

std::vector<std::size_t> GetPixelIndices(
    const std::vector<PointXYZ>& points, const DepthImageView& view)
{
    std::vector<std::size_t> result;
    for (const auto& point : points)
    {
        const auto u = std::llround(point.x / point.z * view.fx + view.cx);
        const auto v = std::llround(point.y / point.z * view.fy + view.cy);
        assert(u >= 0 && u < view.width && v >= 0 && v < view.height);
        result.push_back(static_cast<std::size_t>(v) * view.width + static_cast<std::size_t>(u));
    }
    assert(std::is_sorted(result.begin(), result.end()));
    assert(std::adjacent_find(result.begin(), result.end()) == result.end());
    return result;
}

void TestFixedDepthRulesAndClearRays()
{
    Image image(7U, 5U, 3U);
    image.GetPixel(0U, 0U) = 1.0F;
    image.GetPixel(3U, 0U) = std::numeric_limits<float>::quiet_NaN();
    image.GetPixel(6U, 0U) = 6.0F;
    image.GetPixel(0U, 3U) = 0.2F;
    image.GetPixel(3U, 3U) = 2.0F;
    image.GetPixel(6U, 3U) = std::numeric_limits<float>::infinity();
    image.view.cx = 2.25;
    image.view.cy = 1.75;
    DepthSamplingOptions options;
    options.skip_pixel = 3;
    options.adaptive_edges = false;
    options.emit_clear_rays = false;
    DepthSamplingStats stats;
    auto points = SampleDepthPoints(image.view, options, &stats);
    assert((GetPixelIndices(points, image.view) == std::vector<std::size_t>{0U, 24U}));
    assert(stats.baseline_points == 2U && stats.extra_points == 0U);
    assert(points[0].x == static_cast<float>((0.0 - image.view.cx) / image.view.fx));
    assert(points[1].y == static_cast<float>((3.0 - image.view.cy) * 2.0 / image.view.fy));
    options.emit_clear_rays = true;
    points = SampleDepthPoints(image.view, options, &stats);
    assert((GetPixelIndices(points, image.view) == std::vector<std::size_t>{0U, 3U, 6U, 24U, 27U}));
    for (const std::size_t index : {1U, 2U, 4U})
        assert(points[index].z == static_cast<float>(options.maximum_ray_length_m + 0.1));
    assert(stats.baseline_points == 5U && stats.extra_candidates == 0U);
}

void TestSingletonForegroundAndNearestOriginalPixel()
{
    Image image(8U, 8U);
    DepthSamplingOptions options;
    options.emit_clear_rays = false;
    assert(SampleDepthPoints(image.view, options).size() == 4U);
    image.GetPixel(3U, 3U) = 1.0F;
    const auto original = image.pixels;
    DepthSamplingStats stats;
    const auto points = SampleDepthPoints(image.view, options, &stats);
    assert(
        (GetPixelIndices(points, image.view) == std::vector<std::size_t>{0U, 4U, 27U, 32U, 36U}));
    assert(stats.baseline_points == 4U && stats.extra_candidates == 1U && stats.extra_points == 1U);
    assert(points[2].z == 1.0F);
    assert(image.pixels == original);

    Image tile(2U, 2U);
    tile.GetPixel(1U, 0U) = 1.2F;
    tile.GetPixel(0U, 1U) = 1.0F;
    const auto selected = SampleDepthPoints(tile.view, options, &stats);
    assert((GetPixelIndices(selected, tile.view) == std::vector<std::size_t>{0U, 2U}));
    assert(selected.back().z == 1.0F);
    assert(stats.extra_points == 1U);
}

void TestOriginalNeighborsThresholdAndInvalidMeasurements()
{
    DepthSamplingOptions options;
    options.emit_clear_rays = false;
    options.depth_jump_absolute_m = 0.125;
    options.depth_jump_relative = 0.0;
    Image tile(2U, 2U);
    std::fill(tile.pixels.begin(), tile.pixels.end(), 1.0F);
    tile.GetPixel(1U, 1U) = 1.125F;
    assert(SampleDepthPoints(tile.view, options).size() == 1U);
    tile.GetPixel(1U, 1U) = 1.25F;
    assert((GetPixelIndices(SampleDepthPoints(tile.view, options), tile.view) ==
        std::vector<std::size_t>{0U, 1U}));

    Image boundary(4U, 2U);
    std::fill(boundary.pixels.begin(), boundary.pixels.end(), 1.0F);
    boundary.GetPixel(2U, 0U) = 3.0F;
    // Pixel (1,0) sees the raw farther pixel across its 2x2 tile boundary.
    const auto boundary_indices =
        GetPixelIndices(SampleDepthPoints(boundary.view, options), boundary.view);
    assert(
        std::find(boundary_indices.begin(), boundary_indices.end(), 1U) != boundary_indices.end());
    assert(
        std::find(boundary_indices.begin(), boundary_indices.end(), 2U) == boundary_indices.end());

    Image invalid(2U, 2U);
    std::fill(
        invalid.pixels.begin(), invalid.pixels.end(), std::numeric_limits<float>::quiet_NaN());
    invalid.GetPixel(0U, 0U) = 1.0F;
    invalid.GetPixel(1U, 1U) = 1.0F;
    invalid.GetPixel(1U, 0U) = std::numeric_limits<float>::infinity();
    assert(SampleDepthPoints(invalid.view, options).size() == 1U);
    invalid.GetPixel(0U, 1U) = 3.0F;
    assert((GetPixelIndices(SampleDepthPoints(invalid.view, options), invalid.view) ==
        std::vector<std::size_t>{0U, 3U}));
}

void TestFlyingPixelsSkippedByBothSamplingPaths()
{
    Image image(8U, 8U, 3U);
    image.GetPixel(1U, 1U) = 0.8F;  // Adaptive-only near outlier.
    image.GetPixel(4U, 4U) = 1.0F;  // Baseline near outlier.
    image.GetPixel(0U, 4U) = 4.5F;  // Baseline far outlier.
    const auto original = image.pixels;
    DepthSamplingOptions options;
    options.emit_clear_rays = true;
    const auto unfiltered = GetPixelIndices(SampleDepthPoints(image.view, options), image.view);
    assert(std::binary_search(unfiltered.begin(), unfiltered.end(), 9U));
    assert(std::binary_search(unfiltered.begin(), unfiltered.end(), 32U));
    assert(std::binary_search(unfiltered.begin(), unfiltered.end(), 36U));

    options.reject_flying_pixels = true;
    DepthSamplingStats stats;
    const auto filtered =
        GetPixelIndices(SampleDepthPoints(image.view, options, &stats), image.view);
    assert(!std::binary_search(filtered.begin(), filtered.end(), 0U));
    assert(!std::binary_search(filtered.begin(), filtered.end(), 4U));
    assert(!std::binary_search(filtered.begin(), filtered.end(), 9U));
    assert(!std::binary_search(filtered.begin(), filtered.end(), 32U));
    assert(!std::binary_search(filtered.begin(), filtered.end(), 36U));
    assert(stats.rejected_flying_pixels >= 5U);
    assert(image.pixels == original);

    options.adaptive_edges = false;
    const auto fixed = GetPixelIndices(SampleDepthPoints(image.view, options, &stats), image.view);
    assert(fixed.empty());
    assert(stats.rejected_flying_pixels == 4U);
}

void TestFlyingPixelFilterRequiresTwoOrthogonalNeighbors()
{
    Image image(8U, 8U, 2U);
    image.GetPixel(2U, 2U) = 0.7F;  // Would win the same adaptive tile as the real line.
    image.GetPixel(3U, 1U) = 1.2F;
    image.GetPixel(3U, 2U) = 1.2F;
    image.GetPixel(3U, 3U) = 1.2F;
    image.GetPixel(3U, 4U) = 1.2F;
    image.GetPixel(4U, 4U) = 1.5F;
    image.GetPixel(5U, 5U) = 1.5F;
    image.GetPixel(6U, 6U) = 1.5F;
    DepthSamplingOptions options;
    options.reject_flying_pixels = true;
    options.emit_clear_rays = false;
    const auto points = SampleDepthPoints(image.view, options);
    const auto indices = GetPixelIndices(points, image.view);
    assert(!std::binary_search(indices.begin(), indices.end(), 18U));
    assert(!std::binary_search(indices.begin(), indices.end(), 11U));
    assert(!std::binary_search(indices.begin(), indices.end(), 35U));
    assert(!std::binary_search(indices.begin(), indices.end(), 36U));
    assert(!std::binary_search(indices.begin(), indices.end(), 45U));
    assert(!std::binary_search(indices.begin(), indices.end(), 54U));
    const auto line = std::find(indices.begin(), indices.end(), 19U);
    assert(line != indices.end());
    const auto line_index = static_cast<std::size_t>(line - indices.begin());
    assert(points[line_index].z == 1.2F);
}

void TestFlyingPixelSupportThresholdAndBorder()
{
    Image sparse(5U, 5U, 2U);
    std::fill(sparse.pixels.begin(), sparse.pixels.end(), std::numeric_limits<float>::quiet_NaN());
    sparse.GetPixel(2U, 2U) = 1.0F;
    sparse.GetPixel(1U, 2U) = 0.875F;
    sparse.GetPixel(1U, 1U) = 1.0F;  // A diagonal neighbor cannot support the center.
    DepthSamplingOptions options;
    options.reject_flying_pixels = true;
    options.flying_pixel_depth_tolerance_m = 0.125;
    options.flying_pixel_depth_tolerance_relative = 0.0;
    options.emit_clear_rays = false;
    options.adaptive_edges = false;
    options.skip_pixel = 2;
    DepthSamplingStats stats;
    assert(SampleDepthPoints(sparse.view, options, &stats).empty());
    assert(stats.rejected_flying_pixels == 1U);
    sparse.GetPixel(2U, 1U) = 1.125F;
    const auto supported = SampleDepthPoints(sparse.view, options, &stats);
    assert((GetPixelIndices(supported, sparse.view) == std::vector<std::size_t>{12U}));
    assert(supported.front().z == 1.0F);
    assert(stats.rejected_flying_pixels == 0U);

    Image narrow(3U, 3U);
    options.skip_pixel = 1;
    const auto interior = SampleDepthPoints(narrow.view, options, &stats);
    assert((GetPixelIndices(interior, narrow.view) == std::vector<std::size_t>{4U}));
    assert(stats.rejected_flying_pixels == 8U);
    narrow.GetPixel(0U, 0U) = std::numeric_limits<float>::quiet_NaN();
    options.emit_clear_rays = true;
    assert((GetPixelIndices(SampleDepthPoints(narrow.view, options), narrow.view) ==
        std::vector<std::size_t>{4U}));
}

void TestRadialLimitOddGeometryAndBaseline()
{
    DepthSamplingOptions options;
    options.emit_clear_rays = false;
    Image image(5U, 2U);
    image.view.fx = 1.0;
    image.GetPixel(3U, 1U) = 2.0F;
    const auto outside = SampleDepthPoints(image.view, options);
    assert((GetPixelIndices(outside, image.view) == std::vector<std::size_t>{0U, 4U}));
    // The baseline's optical-Z gate still retains (4,0), even beyond 5m radial range.
    assert(std::hypot(outside.back().x, outside.back().z) > 5.0F);
    image.view.fx = 100.0;
    assert((GetPixelIndices(SampleDepthPoints(image.view, options), image.view) ==
        std::vector<std::size_t>{0U, 4U, 8U}));

    Image mixed_range(4U, 2U);
    mixed_range.view.fx = 1.0;
    std::fill(mixed_range.pixels.begin(), mixed_range.pixels.end(), 4.0F);
    mixed_range.GetPixel(2U, 0U) = 2.0F;
    mixed_range.GetPixel(3U, 1U) = 1.7F;
    // The nearest optical-Z candidate is outside radial range; the same tile
    // still contributes its other eligible foreground observation.
    assert((GetPixelIndices(SampleDepthPoints(mixed_range.view, options), mixed_range.view) ==
        std::vector<std::size_t>{0U, 2U}));

    Image odd(7U, 5U, 3U);
    odd.GetPixel(6U, 4U) = 1.0F;
    assert((GetPixelIndices(SampleDepthPoints(odd.view, options), odd.view) ==
        std::vector<std::size_t>{0U, 4U, 28U, 32U, 34U}));
}

void TestCapacityPreservesBaselineAndNearestExtras()
{
    Image image(8U, 8U);
    image.GetPixel(1U, 1U) = 1.7F;
    image.GetPixel(3U, 1U) = 1.2F;
    image.GetPixel(5U, 1U) = 1.0F;
    image.GetPixel(7U, 1U) = 0.8F;
    DepthSamplingOptions options;
    options.emit_clear_rays = false;
    options.point_capacity = 6U;
    DepthSamplingStats stats;
    const auto points = SampleDepthPoints(image.view, options, &stats);
    assert((GetPixelIndices(points, image.view) ==
        std::vector<std::size_t>{0U, 4U, 13U, 15U, 32U, 36U}));
    assert(stats.baseline_points == 4U && stats.extra_candidates == 4U && stats.extra_points == 2U);
    assert(stats.budget_rejected_extra_points == 2U);
    options.point_capacity = 4U;
    assert(SampleDepthPoints(image.view, options, &stats).size() == 4U);
    assert(stats.extra_points == 0U && stats.budget_rejected_extra_points == 4U);
    options.point_capacity = 3U;
    bool rejected = false;
    try
    {
        (void)SampleDepthPoints(image.view, options);
    }
    catch (const std::length_error&)
    {
        rejected = true;
    }
    assert(rejected);
}

void TestSupportedRasterWorstCaseFitsSharedMemory()
{
    Image image(384U, 288U);
    image.view.fx = image.view.fy = 1000.0;
    for (std::size_t v = 0U; v < image.view.height; ++v)
        for (std::size_t u = 0U; u < image.view.width; ++u)
            image.GetPixel(u, v) = (u + v) % 2U == 0U ? 1.0F : 3.0F;
    DepthSamplingOptions options;
    options.emit_clear_rays = false;
    DepthSamplingStats stats;
    const auto points = SampleDepthPoints(image.view, options, &stats);
    assert(stats.baseline_points == 6912U);
    assert(stats.extra_points == 27648U);
    assert(stats.budget_rejected_extra_points == 0U);
    assert(points.size() == 34560U);
    (void)GetPixelIndices(points, image.view);
}

void TestProjectionCacheUpdatesWhenCalibrationOrSizeChanges()
{
    DepthSampler sampler;
    DepthSamplingOptions options;
    options.emit_clear_rays = false;
    Image first(9U, 7U, 5U);
    first.GetPixel(3U, 3U) = 1.0F;
    first.view.cx = 4.125;
    first.view.cy = 3.025;
    const auto sample_and_check = [&](const Image& image)
    {
        const auto points = sampler.Sample(image.view, options);
        const auto pixels = GetPixelIndices(points, image.view);
        for (std::size_t i = 0; i < pixels.size(); ++i)
        {
            const auto u = pixels[i] % image.view.width;
            const auto v = pixels[i] / image.view.width;
            assert(points[i].z == image.pixels[v * image.row_floats + u]);
            assert(
                std::abs(points[i].x - (u - image.view.cx) * points[i].z / image.view.fx) < 1e-6);
            assert(
                std::abs(points[i].y - (v - image.view.cy) * points[i].z / image.view.fy) < 1e-6);
        }
        return pixels;
    };
    const auto pixels = sample_and_check(first);
    assert((pixels == std::vector<std::size_t>{0U, 4U, 8U, 30U, 36U, 40U, 44U}));
    assert(sample_and_check(first) == pixels);
    first.view.fx = 10.75;
    first.view.cy = 2.5;
    assert(sample_and_check(first) == pixels);
    Image second(5U, 3U, 1U);
    assert((sample_and_check(second) == std::vector<std::size_t>{0U, 4U}));
    assert(sample_and_check(first) == pixels);
}

}  // namespace

int main()
{
    TestFixedDepthRulesAndClearRays();
    TestSingletonForegroundAndNearestOriginalPixel();
    TestOriginalNeighborsThresholdAndInvalidMeasurements();
    TestFlyingPixelsSkippedByBothSamplingPaths();
    TestFlyingPixelFilterRequiresTwoOrthogonalNeighbors();
    TestFlyingPixelSupportThresholdAndBorder();
    TestRadialLimitOddGeometryAndBaseline();
    TestCapacityPreservesBaselineAndNearestExtras();
    TestSupportedRasterWorstCaseFitsSharedMemory();
    TestProjectionCacheUpdatesWhenCalibrationOrSizeChanges();
}

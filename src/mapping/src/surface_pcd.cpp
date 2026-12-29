/**
 * @file surface_pcd.cpp
 * @brief Export the final TSDF surface as an uncompressed XYZ PCD for the planner.
 */
#include "mapping/map_updates.h"

#include <cerrno>
#include <cmath>
#include <cstdio>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <memory>
#include <stdexcept>
#include <system_error>

namespace mapping_ros
{
void ValidateSurfaceOutput(const std::string& path)
{
    const std::filesystem::path output(path);
    if (output.filename().empty() ||
        std::filesystem::exists(std::filesystem::symlink_status(output)))
        throw std::invalid_argument("Expected a new PCD file: " + path);
    if (output.has_parent_path() && !std::filesystem::is_directory(output.parent_path()))
        throw std::invalid_argument(
            "Missing PCD output directory: " + output.parent_path().string());
}

std::size_t SaveSurfacePcd(const std::string& path, const mapping::Map& map,
    float minimum_weight)
{
    ValidateSurfaceOutput(path);
    const auto points = map.GetMeshVertices(minimum_weight);
    if (points.empty())
        throw std::runtime_error("Cannot export an empty TSDF surface");

    const std::string partial = path + ".partial";
    const auto close_file = [](std::FILE* stream) { std::fclose(stream); };
    std::unique_ptr<std::FILE, decltype(close_file)> file(
        std::fopen(partial.c_str(), "wbx"), close_file);
    if (!file)
        throw std::system_error(errno, std::generic_category(), partial);

    try
    {
        if (std::fprintf(file.get(),
                "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\n"
                "COUNT 1 1 1\nWIDTH %zu\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
                "POINTS %zu\nDATA binary\n", points.size(), points.size()) < 0)
            throw std::runtime_error("Cannot write PCD header");
        for (const auto& point : points)
        {
            if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z))
                throw std::runtime_error("Non-finite TSDF surface point");
            const float xyz[] = {point.x, point.y, point.z};
            if (std::fwrite(xyz, sizeof(xyz), 1, file.get()) != 1)
                throw std::runtime_error("Cannot write PCD data");
        }
        if (std::fclose(file.release()) != 0)
            throw std::system_error(errno, std::generic_category(), partial);
        // Same-directory publication rejects a concurrent writer without replacing its map.
        std::filesystem::create_hard_link(partial, path);
    }
    catch (...)
    {
        std::remove(partial.c_str());
        throw;
    }
    std::remove(partial.c_str());
    return points.size();
}
}  // namespace mapping_ros

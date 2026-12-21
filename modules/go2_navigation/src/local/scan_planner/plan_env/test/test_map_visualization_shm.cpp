/**
 * @file test_map_visualization_shm.cpp
 * @brief Test shared voxel updates and visualization cloud generation.
 */
#include <iostream>
#include <stdexcept>

#include "plan_env/map_visualization_clouds.h"

namespace
{
void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

void TestSlots(const std::string& name)
{
    const std::size_t voxels = plan_env::map_visualization::kBlockSize * 2 + 1;
    std::vector<double> occupancy(voxels, 0.0);
    std::vector<char> inflated(voxels, 0);
    plan_env::map_visualization::Geometry geometry;
    plan_env::map_visualization::Writer writer(name, voxels);
    plan_env::map_visualization::Reader reader(name);
    plan_env::map_visualization::Reader second(name);
    plan_env::map_visualization::Reader latest(name);
    Require(!writer.HasReader(), "unexpected reader interest");
    Require(!reader.Read([](const plan_env::map_visualization::SnapshotView&) {}),
        "unpublished buffer");
    Require(writer.HasReader(), "reader interest missing");

    occupancy.front() = 1.0;
    inflated.back() = 1;
    auto publish = [&] { return writer.Publish(geometry, occupancy.data(), inflated.data(), 1.0); };
    Require(publish(), "initial publish failed");
    Require(reader.Read(
                [&](const plan_env::map_visualization::SnapshotView& held)
                {
                    const auto* held_flags = held.flags;
                    Require(held_flags[0] == plan_env::map_visualization::kOccupied &&
                            held_flags[voxels - 1] == plan_env::map_visualization::kInflated,
                        "initial flags");
                    occupancy.front() = 0.0;
                    writer.Mark(0);
                    geometry.min_index[0] = 1;
                    Require(publish(), "publish blocked by one reader");
                    Require(
                        second.Read(
                            [&](const plan_env::map_visualization::SnapshotView& view)
                            {
                                const auto& layout = view.geometry;
                                const auto* flags = view.flags;
                                Require(layout.min_index[0] == 1 && flags[0] == 0 &&
                                        flags[voxels - 1] == plan_env::map_visualization::kInflated,
                                    "second slot out of sync");
                                occupancy.back() = 2.0;
                                writer.Mark(voxels - 1);
                                Require(
                                    publish(), "publish blocked by two readers with a free slot");
                                inflated.front() = 1;
                                writer.Mark(0);
                                Require(!publish(), "writer reused a leased slot");
                                Require(flags[voxels - 1] == plan_env::map_visualization::kInflated,
                                    "second slot changed under its reader");
                            }),
                        "second reader missed slot");
                    Require(held.geometry.min_index[0] == 0 &&
                            held_flags[0] == plan_env::map_visualization::kOccupied,
                        "first slot changed under its reader");
                }),
        "first reader missed slot");
    Require(publish(), "slot not reusable after lease release");
    Require(latest.Read(
                [&](const plan_env::map_visualization::SnapshotView& view)
                {
                    const auto* flags = view.flags;
                    Require(flags[0] == plan_env::map_visualization::kInflated &&
                            flags[voxels - 1] ==
                                (plan_env::map_visualization::kOccupied |
                                    plan_env::map_visualization::kInflated),
                        "reused slot missed dirty blocks");
                }),
        "latest reader missed slot");

    reader.Close();
    second.Close();
    latest.Close();
    Require(!writer.HasReader(), "reader interest did not clear");
}

void TestClouds()
{
    const plan_env::map_visualization::Geometry geometry{
        {2, 2, 3}, {-2, 4, -1}, {1, 1, 2}, 1.0, 0.5};
    std::array<std::uint8_t, 12> flags{};
    flags[11] = plan_env::map_visualization::kOccupied |
        plan_env::map_visualization::kInflated; // First visible voxel in wrapped XYZ order.
    flags[9] = plan_env::map_visualization::kOccupied;
    flags[10] = plan_env::map_visualization::kInflated; // Above the visualization ceiling.
    std::vector<plan_env::map_visualization::Point> occupied, inflated;
    plan_env::map_visualization::CloudCache cache;
    const std::uint64_t revision = 1;
    Require(cache.Update(plan_env::map_visualization::SnapshotView{
                geometry, flags.data(), &revision, flags.size(), 1}),
        "new map not detected");
    cache.Build(occupied, inflated, true, true);
    Require(occupied ==
            std::vector<plan_env::map_visualization::Point>{
                {-1.5F, 4.5F, -0.5F}, {-1.5F, 4.5F, 0.5F}},
        "occupancy coordinates or ordering changed");
    Require(inflated == std::vector<plan_env::map_visualization::Point>{{-1.5F, 4.5F, -0.5F}},
        "inflation coordinates or height cutoff changed");
}

void TestDirtyBlocks()
{
    plan_env::map_visualization::Geometry map{{13, 6, 67}, {-10, 9, -80}, {11, 2, 63}, 0.05, -1.25};
    const std::size_t size = map.size[0] * map.size[1] * map.size[2];
    std::vector<std::uint8_t> flags(size);
    std::vector<std::uint64_t> revisions(plan_env::map_visualization::GetBlockCount(size), 1);
    plan_env::map_visualization::CloudCache cache;
    std::vector<plan_env::map_visualization::Point> occupied, inflated;
    std::vector<plan_env::map_visualization::Point> expected_occupied, expected_inflated;

    const auto check = [&](bool with_occupied, bool with_inflated)
    {
        cache.Build(occupied, inflated, with_occupied, with_inflated);
        expected_occupied.clear();
        expected_inflated.clear();
        for (int x = 0; x < map.size[0]; ++x)
            for (int y = 0; y < map.size[1]; ++y)
                for (int z = 0; z < map.size[2]; ++z)
                {
                    const double height = (map.min_index[2] + z + 0.5) * map.resolution;
                    if (height > map.max_visible_z)
                        break;
                    const int ring_x = (map.ring_min[0] + x) % map.size[0];
                    const int ring_y = (map.ring_min[1] + y) % map.size[1];
                    const int ring_z = (map.ring_min[2] + z) % map.size[2];
                    const auto state =
                        flags[(ring_x * map.size[1] + ring_y) * map.size[2] + ring_z];
                    const plan_env::map_visualization::Point pt{
                        static_cast<float>((map.min_index[0] + x + 0.5) * map.resolution),
                        static_cast<float>((map.min_index[1] + y + 0.5) * map.resolution),
                        static_cast<float>(height)};
                    if (with_occupied && (state & plan_env::map_visualization::kOccupied))
                        expected_occupied.push_back(pt);
                    if (with_inflated && (state & plan_env::map_visualization::kInflated))
                        expected_inflated.push_back(pt);
                }
        Require(occupied == expected_occupied && inflated == expected_inflated,
            "cached point clouds differ from scalar traversal");
    };

    for (std::size_t i = 0; i < size; ++i)
        flags[i] = (i % 7 == 0 ? plan_env::map_visualization::kOccupied : 0) |
            (i % 3 == 0 ? plan_env::map_visualization::kInflated : 0);
    const auto refresh = [&](std::uint64_t connection = 1)
    {
        return cache.Update(plan_env::map_visualization::SnapshotView{
            map, flags.data(), revisions.data(), size, connection});
    };
    Require(refresh(), "initial index not built");
    check(true, true);
    Require(!refresh(), "identical snapshot rebuilt");

    std::fill(flags.begin() + plan_env::map_visualization::kBlockSize, flags.end(),
        plan_env::map_visualization::kOccupied);
    ++revisions[1];
    map.ring_min[2] = 59;
    ++map.min_index[2];
    Require(refresh(), "updated partial block and ring shift missed");
    check(true, true);
    check(false, true);

    map.max_visible_z = 5.0;
    Require(refresh(), "visible height change missed");
    check(true, false);

    // A restarted writer may reuse revision numbers.
    std::fill(flags.begin(), flags.end(), plan_env::map_visualization::kInflated);
    Require(refresh(2), "reconnected map did not invalidate the cache");
    check(true, true);
}
} // namespace

int main()
{
    try
    {
        TestSlots("/scan_map_vis_test_" + std::to_string(::getpid()));
        TestClouds();
        TestDirtyBlocks();
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}

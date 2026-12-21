/**
 * @file map_visualization_clouds.h
 * @brief Update occupied voxel indices and visualization point clouds.
 */
#ifndef MAP_VISUALIZATION_CLOUDS_H
#define MAP_VISUALIZATION_CLOUDS_H

#include <cstring>

#include "plan_env/map_visualization_shm.h"

namespace plan_env::map_visualization
{
using Point = std::array<float, 3>;

class CloudCache
{
public:
    // Index only blocks changed since the last read. The masks are in physical
    // ring-buffer order and remain valid when the window or height cut moves.
    bool Update(const SnapshotView& snapshot)
    {
        const auto& map = snapshot.geometry;
        int visible_z = 0;
        while (visible_z < map.size[2] &&
            !((map.min_index[2] + visible_z + 0.5) * map.resolution > map.max_visible_z))
            ++visible_z;

        const bool new_source = connection_ != snapshot.connection || geometry_.size != map.size;
        bool changed = new_source || visible_z_ != visible_z ||
            geometry_.min_index != map.min_index || geometry_.ring_min != map.ring_min ||
            geometry_.resolution != map.resolution;
        geometry_ = map;
        visible_z_ = visible_z;
        if (new_source)
        {
            connection_ = snapshot.connection;
            revisions_.assign(GetBlockCount(snapshot.voxel_count), 0);
            masks_.resize((snapshot.voxel_count + kWordBits - 1) / kWordBits);
        }

        for (std::size_t block = 0; block < revisions_.size(); ++block)
        {
            if (revisions_[block] == snapshot.revisions[block])
                continue;
            changed = true;
            revisions_[block] = snapshot.revisions[block];
            const auto begin = block * kBlockSize;
            const auto end = std::min(begin + kBlockSize, snapshot.voxel_count);
            for (auto pos = begin; pos < end; pos += kWordBits)
                masks_[pos / kWordBits] =
                    PackFlags(snapshot.flags + pos, std::min(kWordBits, end - pos));
        }
        return changed;
    }

    void Build(std::vector<Point>& occupied, std::vector<Point>& inflated, bool show_occupied,
        bool show_inflated)
    {
        occupied.clear();
        inflated.clear();
        if (visible_z_ == 0 || (!show_occupied && !show_inflated))
            return;

        const auto& map = geometry_;
        const auto center = [&](int index) { return (index + 0.5) * map.resolution; };
        const int z_start = map.ring_min[2];
        const int z_size = map.size[2];
        const int z_first_count = std::min(visible_z_, z_size - z_start);
        const int z_second_count = visible_z_ - z_first_count;
        z_coordinates_.resize(z_size);
        for (int z = 0; z < z_first_count; ++z)
            z_coordinates_[z_start + z] = center(map.min_index[2] + z);
        for (int z = 0; z < z_second_count; ++z)
            z_coordinates_[z] = center(map.min_index[2] + z_first_count + z);

        int ring_x = map.ring_min[0];
        for (int x = 0; x < map.size[0]; ++x)
        {
            const float world_x = center(map.min_index[0] + x);
            int ring_y = map.ring_min[1];
            for (int y = 0; y < map.size[1]; ++y)
            {
                const float world_y = center(map.min_index[1] + y);
                const auto column =
                    (static_cast<std::size_t>(ring_x) * map.size[1] + ring_y) * z_size;
                const auto emit = [&](std::size_t address, bool is_occupied, bool is_inflated)
                {
                    const Point point{world_x, world_y, z_coordinates_[address - column]};
                    if (is_occupied)
                        occupied.push_back(point);
                    if (is_inflated)
                        inflated.push_back(point);
                };
                Visit(column + z_start, column + z_start + z_first_count, show_occupied,
                    show_inflated, emit);
                if (z_second_count)
                    Visit(column, column + z_second_count, show_occupied, show_inflated, emit);
                if (++ring_y == map.size[1])
                    ring_y = 0;
            }
            if (++ring_x == map.size[0])
                ring_x = 0;
        }
    }

private:
    static constexpr std::size_t kWordBits = 64;
    static_assert(kBlockSize % kWordBits == 0);

    struct Masks
    {
        std::uint64_t occupied{};
        std::uint64_t inflated{};
    };

    // Each byte contains two flags. Compress their bit lanes into two
    // bitsets, eight input voxels at a time.
    static std::uint64_t PackLowBits(std::uint64_t bytes)
    {
        return ((bytes & 0x0101010101010101ULL) * 0x0102040810204080ULL) >> 56;
    }

    static Masks PackFlags(const std::uint8_t* flags, std::size_t count)
    {
        Masks masks;
        std::size_t offset = 0;
        for (; offset + 8 <= count; offset += 8)
        {
            std::uint64_t bytes;
            std::memcpy(&bytes, flags + offset, sizeof(bytes));
#if __BYTE_ORDER__ == __ORDER_BIG_ENDIAN__
            bytes = __builtin_bswap64(bytes);
#endif
            masks.occupied |= PackLowBits(bytes) << offset;
            masks.inflated |= PackLowBits(bytes >> 1) << offset;
        }
        for (; offset < count; ++offset)
        {
            masks.occupied |= std::uint64_t((flags[offset] & kOccupied) != 0) << offset;
            masks.inflated |= std::uint64_t((flags[offset] & kInflated) != 0) << offset;
        }
        return masks;
    }

    template <typename Emit>
    void Visit(std::size_t first, std::size_t end, bool show_occupied, bool show_inflated,
        const Emit& emit) const
    {
        const auto first_word = first / kWordBits;
        const auto last_word = (end - 1) / kWordBits;
        for (auto word = first_word; word <= last_word; ++word)
        {
            const auto occupied = show_occupied ? masks_[word].occupied : 0;
            const auto inflated = show_inflated ? masks_[word].inflated : 0;
            auto hits = occupied | inflated;
            if (word == first_word)
                hits &= ~std::uint64_t{0} << (first % kWordBits);
            if (word == last_word)
                hits &= ~std::uint64_t{0} >> (kWordBits - 1 - (end - 1) % kWordBits);
            while (hits)
            {
                const auto bit = __builtin_ctzll(hits);
                const auto flag = std::uint64_t{1} << bit;
                emit(word * kWordBits + bit, occupied & flag, inflated & flag);
                hits &= hits - 1;
            }
        }
    }

    Geometry geometry_{};
    std::uint64_t connection_{};
    int visible_z_{};
    std::vector<std::uint64_t> revisions_;
    std::vector<Masks> masks_;
    std::vector<float> z_coordinates_;
};
} // namespace plan_env::map_visualization

#endif // MAP_VISUALIZATION_CLOUDS_H

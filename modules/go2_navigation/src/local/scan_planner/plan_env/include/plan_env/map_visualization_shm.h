/**
 * @file map_visualization_shm.h
 * @brief Exchange changed voxel blocks between SCAN and its visualizer.
 */
#ifndef MAP_VISUALIZATION_SHM_H
#define MAP_VISUALIZATION_SHM_H

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace plan_env::map_visualization
{
constexpr std::uint8_t kOccupied = 1;
constexpr std::uint8_t kInflated = 2;

struct Geometry
{
    std::array<int, 3> size{};
    std::array<int, 3> min_index{};
    std::array<int, 3> ring_min{};
    double resolution{};
    double max_visible_z{};
};

constexpr std::uint32_t kMagic = 0x534D5632U; // SCAN map visualization, version 2
constexpr std::uint32_t kSlotCount = 3;
constexpr std::size_t kBlockSize = 4096;
constexpr off_t kReaderInterest = kSlotCount;

struct Header
{
    std::atomic<std::uint32_t> magic{0};
    std::atomic<std::uint32_t> published{kSlotCount};
    std::size_t voxel_count{};
    std::array<Geometry, kSlotCount> geometry{};
};

static_assert(std::atomic<std::uint32_t>::is_always_lock_free);

// Separate byte-range locks in the SHM object protect each slot. The kernel
// releases a reader's lease when it exits, including after a crash.
inline bool SetLock(int fd, off_t offset, short type)
{
    struct flock lock{};
    lock.l_type = type;
    lock.l_whence = SEEK_SET;
    lock.l_start = offset;
    lock.l_len = 1;
    return ::fcntl(fd, F_OFD_SETLK, &lock) == 0;
}

class SlotLock
{
public:
    SlotLock(int fd, std::uint32_t slot, short type)
        : fd_(fd), slot_(slot), held_(SetLock(fd, slot, type))
    {
    }

    ~SlotLock()
    {
        if (held_)
            SetLock(fd_, slot_, F_UNLCK);
    }

    SlotLock(const SlotLock&) = delete;
    SlotLock& operator=(const SlotLock&) = delete;

    explicit operator bool() const
    {
        return held_;
    }

private:
    int fd_;
    std::uint32_t slot_;
    bool held_;
};

inline std::size_t GetBlockCount(std::size_t voxels)
{
    return voxels ? (voxels - 1) / kBlockSize + 1 : 0;
}

inline std::uint64_t* GetSlotRevisions(Header* header, std::uint32_t slot)
{
    return reinterpret_cast<std::uint64_t*>(header + 1) + slot * GetBlockCount(header->voxel_count);
}

inline std::uint8_t* GetSlotData(Header* header, std::uint32_t slot)
{
    return reinterpret_cast<std::uint8_t*>(GetSlotRevisions(header, kSlotCount)) +
        slot * header->voxel_count;
}

inline std::size_t GetMappingSize(std::size_t voxels)
{
    const auto revision_bytes = GetBlockCount(voxels) * sizeof(std::uint64_t);
    const auto max_slot_bytes = (std::numeric_limits<off_t>::max() - sizeof(Header)) / kSlotCount;
    if (voxels == 0 || voxels > max_slot_bytes - revision_bytes)
        return 0;
    return sizeof(Header) + kSlotCount * (revision_bytes + voxels);
}

class Writer
{
public:
    Writer(std::string name, std::size_t voxels)
        : name_(std::move(name)), size_(GetMappingSize(voxels))
    {
        if (!size_)
            throw std::invalid_argument("Invalid SCAN visualization map size");
        revisions_.resize(GetBlockCount(voxels), revision_);
        fd_ = ::shm_open(name_.c_str(), O_RDWR | O_CREAT | O_EXCL | O_CLOEXEC, 0600);
        if (fd_ < 0)
            throw std::runtime_error("Could not create SCAN visualization SHM " + name_);
        if (::posix_fallocate(fd_, 0, static_cast<off_t>(size_)) == 0)
        {
            void* data = ::mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
            if (data != MAP_FAILED)
            {
                header_ = new (data) Header{};
                header_->voxel_count = voxels;
                new (header_ + 1) std::uint64_t[kSlotCount * revisions_.size()]{};
                header_->magic.store(kMagic, std::memory_order_release);
                return;
            }
        }
        ::close(fd_);
        ::shm_unlink(name_.c_str());
        throw std::runtime_error("Could not allocate SCAN visualization SHM " + name_);
    }

    ~Writer()
    {
        header_->magic.store(0, std::memory_order_release);
        ::munmap(header_, size_);
        ::close(fd_);
        ::shm_unlink(name_.c_str());
    }

    Writer(const Writer&) = delete;
    Writer& operator=(const Writer&) = delete;

    // GridMap calls Mark() and Publish() under its map lock.
    void Mark(std::size_t first, std::size_t count = 1)
    {
        if (count)
            std::fill(revisions_.begin() + first / kBlockSize,
                revisions_.begin() + (first + count - 1) / kBlockSize + 1, revision_);
    }

    bool HasReader() const
    {
        struct flock lock{};
        lock.l_type = F_WRLCK;
        lock.l_whence = SEEK_SET;
        lock.l_start = kReaderInterest;
        lock.l_len = 1;
        return ::fcntl(fd_, F_OFD_GETLK, &lock) == 0 && lock.l_type != F_UNLCK;
    }

    bool Publish(
        const Geometry& geometry, const double* occupancy, const char* inflated, double threshold)
    {
        const auto previous = header_->published.load(std::memory_order_relaxed);
        for (std::uint32_t offset = 1; offset <= kSlotCount; ++offset)
        {
            const std::uint32_t slot = (previous + offset) % kSlotCount;
            if (slot == previous)
                continue;
            SlotLock lock(fd_, slot, F_WRLCK);
            if (!lock)
                continue;

            auto* data = GetSlotData(header_, slot);
            auto* versions = GetSlotRevisions(header_, slot);
            for (std::size_t block = 0; block < revisions_.size(); ++block)
            {
                if (versions[block] == revisions_[block])
                    continue;
                const auto begin = block * kBlockSize;
                const auto end = std::min(begin + kBlockSize, header_->voxel_count);
                for (auto i = begin; i < end; ++i)
                    data[i] = (occupancy[i] >= threshold ? kOccupied : 0) |
                        (inflated[i] != 0 ? kInflated : 0);
                versions[block] = revisions_[block];
            }
            header_->geometry[slot] = geometry;
            header_->published.store(slot, std::memory_order_release);
            ++revision_;
            return true;
        }
        return false; // Keep the last complete version if readers are busy.
    }

private:
    std::string name_;
    std::size_t size_;
    int fd_{-1};
    Header* header_{nullptr};
    std::uint64_t revision_{1};
    std::vector<std::uint64_t> revisions_;
};

// All pointers are valid only during the Reader::Read callback.
struct SnapshotView
{
    const Geometry& geometry;
    const std::uint8_t* flags;
    const std::uint64_t* revisions;
    std::size_t voxel_count;
    std::uint64_t connection;
};

class Reader
{
public:
    explicit Reader(std::string name) : name_(std::move(name)) {}

    ~Reader()
    {
        Close();
    }

    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;

    template <typename Callback>
    bool Read(Callback&& callback)
    {
        if (header_ && header_->magic.load(std::memory_order_acquire) != kMagic)
            Close();
        if (!header_ && !Open())
            return false;
        const auto slot = header_->published.load(std::memory_order_acquire);
        if (slot >= kSlotCount)
            return false;
        SlotLock lock(fd_, slot, F_RDLCK);
        if (!lock || slot != header_->published.load(std::memory_order_acquire))
            return false;
        callback(SnapshotView{header_->geometry[slot], GetSlotData(header_, slot),
            GetSlotRevisions(header_, slot), header_->voxel_count, connection_});
        return true;
    }

    void Close()
    {
        if (header_)
            ::munmap(header_, size_);
        if (fd_ >= 0)
            ::close(fd_);
        header_ = nullptr;
        fd_ = -1;
    }

private:
    bool Open()
    {
        fd_ = ::shm_open(name_.c_str(), O_RDONLY | O_CLOEXEC, 0);
        if (fd_ < 0)
            return false;
        struct stat info{};
        if (::fstat(fd_, &info) == 0 && info.st_size >= static_cast<off_t>(sizeof(Header)))
        {
            size_ = static_cast<std::size_t>(info.st_size);
            void* data = ::mmap(nullptr, size_, PROT_READ, MAP_SHARED, fd_, 0);
            if (data != MAP_FAILED)
            {
                header_ = static_cast<Header*>(data);
                if (header_->magic.load(std::memory_order_acquire) == kMagic &&
                    GetMappingSize(header_->voxel_count) == size_ &&
                    SetLock(fd_, kReaderInterest, F_RDLCK))
                {
                    ++connection_;
                    return true;
                }
            }
        }
        Close();
        return false;
    }

    std::string name_;
    int fd_{-1};
    std::size_t size_{};
    Header* header_{nullptr};
    std::uint64_t connection_{};
};
} // namespace plan_env::map_visualization

#endif // MAP_VISUALIZATION_SHM_H

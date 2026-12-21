/**
 * @file navigation_shm.h
 * @brief Read synchronized body poses and depth clouds from the navigation bridge.
 */
#ifndef NAVIGATION_SHM_H
#define NAVIGATION_SHM_H

#include <atomic>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace uav_navigation_shm
{
constexpr std::uint64_t kMagic = 0x5541564E41563131ULL;
constexpr std::uint32_t kVersion = 1U;
constexpr std::uint32_t kMaxPoints = 65536U;
constexpr const char* kDefaultName = "/uav_navigation_input_v1";

struct PoseRecord
{
    std::int64_t stamp_ns{0};
    double position[3]{0.0, 0.0, 0.0};
    double orientation_xyzw[4]{0.0, 0.0, 0.0, 1.0};
};

struct PointXYZ
{
    float x{0.0F};
    float y{0.0F};
    float z{0.0F};
};

struct alignas(64) PoseSlot
{
    std::atomic<std::uint64_t> sequence;
    PoseRecord pose;
};

struct alignas(64) CloudSlot
{
    std::atomic<std::uint64_t> sequence;
    PoseRecord sensor_pose;
    std::uint32_t point_count{0U};
    std::uint32_t reserved{0U};
    PointXYZ points[kMaxPoints];
};

struct SharedRegion
{
    std::atomic<std::uint64_t> magic;
    std::uint32_t version{0U};
    std::uint32_t region_size{0U};
    std::uint32_t max_points{0U};
    std::uint32_t writer_pid{0U};
    PoseSlot body;
    CloudSlot cloud;
};

static_assert(std::atomic<std::uint64_t>::is_always_lock_free,
    "navigation SHM requires lock-free 64-bit atomics");
static_assert(sizeof(PointXYZ) == 3U * sizeof(float), "unexpected PointXYZ layout");

class Reader
{
public:
    explicit Reader(const std::string& name) : name_(name)
    {
        if (name_.empty() || name_.front() != '/')
            throw std::invalid_argument("navigation SHM name must start with '/'");
    }

    ~Reader()
    {
        if (region_)
            ::munmap(const_cast<SharedRegion*>(region_), sizeof(SharedRegion));
        if (fd_ >= 0)
            ::close(fd_);
    }

    Reader(const Reader&) = delete;
    Reader& operator=(const Reader&) = delete;

    /// Return true only if the mapped writer advertises a compatible record layout.
    bool IsValid() const
    {
        return region_ && region_->magic.load(std::memory_order_acquire) == kMagic &&
            region_->version == kVersion && region_->region_size == sizeof(SharedRegion) &&
            region_->max_points == kMaxPoints;
    }

    std::uint32_t GetWriterPid() const
    {
        return IsValid() ? region_->writer_pid : 0U;
    }

    // PID associated with the last successful body read, for the same reader thread.
    std::uint32_t BodyWriterPid() const
    {
        return body_writer_pid_;
    }

    /// Read a fresh body pose, advancing the caller’s sequence on success.
    bool ReadBody(std::uint64_t& last_sequence, PoseRecord& pose)
    {
        if (!PrepareRead(last_sequence, body_writer_pid_))
            return false;
        if (!ReadSlot(region_->body.sequence, last_sequence, [&]() { pose = region_->body.pose; }))
            return false;
        return FinishRead(last_sequence, body_writer_pid_);
    }

    /// Copy a fresh cloud and its sensor pose. False means no stable new snapshot.
    bool ReadCloud(
        std::uint64_t& last_sequence, PoseRecord& sensor_pose, std::vector<PointXYZ>& points)
    {
        if (!PrepareRead(last_sequence, cloud_writer_pid_))
            return false;
        for (int attempt = 0; attempt < 4; ++attempt)
        {
            const std::uint64_t before = region_->cloud.sequence.load(std::memory_order_acquire);
            if (before == 0U || before == last_sequence || (before & 1U) != 0U)
                return false;
            const std::uint32_t count = region_->cloud.point_count;
            if (count > kMaxPoints)
                return false;
            sensor_pose = region_->cloud.sensor_pose;
            points.assign(region_->cloud.points, region_->cloud.points + count);
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint64_t after = region_->cloud.sequence.load(std::memory_order_acquire);
            if (before == after && (after & 1U) == 0U)
            {
                last_sequence = after;
                return FinishRead(last_sequence, cloud_writer_pid_);
            }
        }
        return false;
    }

private:
    // Called by the existing sensor/control loops. A missing or initializing
    // writer is ordinary "no new data", never a constructor wait or exception.
    bool TryOpen()
    {
        fd_ = ::shm_open(name_.c_str(), O_RDONLY | O_CLOEXEC, 0);
        if (fd_ < 0)
            return false;
        struct stat status{};
        if (::fstat(fd_, &status) != 0 ||
            status.st_size != static_cast<off_t>(sizeof(SharedRegion)))
        {
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        void* address = ::mmap(nullptr, sizeof(SharedRegion), PROT_READ, MAP_SHARED, fd_, 0);
        if (address == MAP_FAILED)
        {
            ::close(fd_);
            fd_ = -1;
            return false;
        }
        // The writer reinitializes this persistent object in place on restart.
        // Keep the mapping while magic is zero so the next loop can observe it.
        region_ = static_cast<const SharedRegion*>(address);
        return IsValid();
    }

    bool PrepareRead(std::uint64_t& last_sequence, std::uint32_t& last_writer_pid)
    {
        if ((!region_ && !TryOpen()) || !IsValid())
        {
            last_sequence = 0U;
            last_writer_pid = 0U;
            return false;
        }
        const auto pid = region_->writer_pid;
        if (last_writer_pid != pid)
            last_sequence = 0U;
        last_writer_pid = pid;
        return true;
    }

    bool FinishRead(std::uint64_t& last_sequence, std::uint32_t& last_writer_pid) const
    {
        if (IsValid() && region_->writer_pid == last_writer_pid)
            return true;
        last_sequence = 0U;
        last_writer_pid = 0U;
        return false;
    }

    template <class Callback>
    static bool ReadSlot(
        const std::atomic<std::uint64_t>& sequence, std::uint64_t& last_sequence, Callback callback)
    {
        for (int attempt = 0; attempt < 4; ++attempt)
        {
            const std::uint64_t before = sequence.load(std::memory_order_acquire);
            if (before == 0U || before == last_sequence || (before & 1U) != 0U)
                return false;
            callback();
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint64_t after = sequence.load(std::memory_order_acquire);
            if (before == after && (after & 1U) == 0U)
            {
                last_sequence = after;
                return true;
            }
        }
        return false;
    }

    std::string name_;
    int fd_{-1};
    const SharedRegion* region_{nullptr};
    std::uint32_t body_writer_pid_{0U};
    std::uint32_t cloud_writer_pid_{0U};
};
} // namespace uav_navigation_shm

#endif // NAVIGATION_SHM_H

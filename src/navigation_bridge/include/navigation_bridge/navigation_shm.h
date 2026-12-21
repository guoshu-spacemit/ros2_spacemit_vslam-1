/**
 * @file navigation_shm.h
 * @brief Share timestamped body poses and point clouds with the navigation processes.
 */
#ifndef NAVIGATION_SHM_H
#define NAVIGATION_SHM_H

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

namespace uav_navigation_shm
{

constexpr std::uint64_t kMagic = 0x5541564E41563131ULL;  // "UAVNAV11"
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

class Writer
{
public:
    explicit Writer(const std::string& name) : name_(name)
    {
        if (name_.empty() || name_.front() != '/')
        {
            throw std::invalid_argument("navigation SHM name must start with '/'");
        }
        fd_ = ::shm_open(name_.c_str(), O_CREAT | O_RDWR, 0666);
        if (fd_ < 0)
        {
            ThrowSystemError("shm_open");
        }
        if (::fchmod(fd_, 0666) != 0 || ::ftruncate(fd_, sizeof(SharedRegion)) != 0)
        {
            const int saved_errno = errno;
            ::close(fd_);
            fd_ = -1;
            errno = saved_errno;
            ThrowSystemError("prepare shared memory");
        }
        void* address =
            ::mmap(nullptr, sizeof(SharedRegion), PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
        if (address == MAP_FAILED)
        {
            const int saved_errno = errno;
            ::close(fd_);
            fd_ = -1;
            errno = saved_errno;
            ThrowSystemError("mmap");
        }
        std::memset(address, 0, sizeof(SharedRegion));
        region_ = static_cast<SharedRegion*>(address);
        new (&region_->magic) std::atomic<std::uint64_t>(0U);
        new (&region_->body.sequence) std::atomic<std::uint64_t>(0U);
        new (&region_->cloud.sequence) std::atomic<std::uint64_t>(0U);
        region_->version = kVersion;
        region_->region_size = static_cast<std::uint32_t>(sizeof(SharedRegion));
        region_->max_points = kMaxPoints;
        region_->writer_pid = static_cast<std::uint32_t>(::getpid());
        region_->magic.store(kMagic, std::memory_order_release);
    }

    ~Writer()
    {
        if (region_)
        {
            region_->magic.store(0U, std::memory_order_release);
            ::munmap(region_, sizeof(SharedRegion));
        }
        if (fd_ >= 0)
        {
            ::close(fd_);
        }
    }

    Writer(const Writer&) = delete;
    Writer& operator=(const Writer&) = delete;

    void WriteBody(const PoseRecord& pose)
    {
        WriteSlot(region_->body.sequence, [&]() { region_->body.pose = pose; });
    }

    void WriteCloud(
        const PoseRecord& sensor_pose, const PointXYZ* points, std::uint32_t point_count)
    {
        if (point_count > kMaxPoints || (point_count > 0U && points == nullptr))
        {
            throw std::length_error("navigation point cloud exceeds SHM capacity");
        }
        WriteSlot(region_->cloud.sequence,
            [&]()
            {
                region_->cloud.sensor_pose = sensor_pose;
                region_->cloud.point_count = point_count;
                if (point_count > 0U)
                {
                    std::memcpy(region_->cloud.points, points,
                        static_cast<std::size_t>(point_count) * sizeof(PointXYZ));
                }
            });
    }

private:
    template <class Callback>
    static void WriteSlot(std::atomic<std::uint64_t>& sequence, Callback callback)
    {
        sequence.fetch_add(1U, std::memory_order_acq_rel);
        callback();
        sequence.fetch_add(1U, std::memory_order_release);
    }

    [[noreturn]] void ThrowSystemError(const char* operation) const
    {
        throw std::runtime_error(
            std::string(operation) + " failed for " + name_ + ": " + std::strerror(errno));
    }

    std::string name_;
    int fd_{-1};
    SharedRegion* region_{nullptr};
};

}  // namespace uav_navigation_shm

#endif  // NAVIGATION_SHM_H

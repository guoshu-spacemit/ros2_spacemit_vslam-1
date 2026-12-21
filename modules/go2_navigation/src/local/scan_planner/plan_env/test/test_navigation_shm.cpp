/**
 * @file test_navigation_shm.cpp
 * @brief Verify pose and point cloud delivery across shared-memory restarts.
 */
#include <chrono>
#include <cstring>
#include <iostream>
#include <new>
#include <stdexcept>
#include <sys/wait.h>

#include "plan_env/navigation_shm.h"

namespace
{
void Require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

// A separate writer process publishes the wire protocol through real POSIX SHM.
// Pipes control creation/reset boundaries without scheduling sleeps.
void Initialize(uav_navigation_shm::SharedRegion* region)
{
    std::memset(static_cast<void*>(region), 0, sizeof(uav_navigation_shm::SharedRegion));
    new (&region->magic) std::atomic<std::uint64_t>(0U);
    new (&region->body.sequence) std::atomic<std::uint64_t>(0U);
    new (&region->cloud.sequence) std::atomic<std::uint64_t>(0U);
    region->version = uav_navigation_shm::kVersion;
    region->region_size = sizeof(uav_navigation_shm::SharedRegion);
    region->max_points = uav_navigation_shm::kMaxPoints;
    region->writer_pid = static_cast<std::uint32_t>(::getpid());
    region->magic.store(uav_navigation_shm::kMagic, std::memory_order_release);
}

void Publish(uav_navigation_shm::SharedRegion* region, std::int64_t stamp)
{
    region->body.sequence.fetch_add(1U, std::memory_order_acq_rel);
    region->body.pose.stamp_ns = stamp;
    region->body.pose.position[0] = 7.0;
    region->body.sequence.fetch_add(1U, std::memory_order_release);
    region->cloud.sequence.fetch_add(1U, std::memory_order_acq_rel);
    region->cloud.sensor_pose.stamp_ns = stamp;
    region->cloud.point_count = 1U;
    region->cloud.points[0] = uav_navigation_shm::PointXYZ{1.0F, 2.0F, 3.0F};
    region->cloud.sequence.fetch_add(1U, std::memory_order_release);
}

void ExchangeToken(int fd, bool send)
{
    char value = 'x';
    Require((send ? ::write(fd, &value, 1) : ::read(fd, &value, 1)) == 1,
        "writer synchronization failed");
}

void CheckRecords(uav_navigation_shm::Reader& reader, std::uint64_t& body_sequence,
    std::uint64_t& cloud_sequence, std::int64_t stamp)
{
    uav_navigation_shm::PoseRecord body, sensor;
    std::vector<uav_navigation_shm::PointXYZ> points;
    Require(reader.ReadBody(body_sequence, body), "body not received");
    Require(body.stamp_ns == stamp && body.position[0] == 7.0, "wrong body payload");
    Require(reader.ReadCloud(cloud_sequence, sensor, points), "cloud not received");
    Require(sensor.stamp_ns == stamp && points.size() == 1U && points[0].z == 3.0F,
        "wrong cloud payload");
    Require(!reader.ReadBody(body_sequence, body), "duplicate body accepted");
    Require(!reader.ReadCloud(cloud_sequence, sensor, points), "duplicate cloud accepted");
}

void VerifyWriterRestart(uav_navigation_shm::Reader& reader,
    uav_navigation_shm::SharedRegion* region, bool observe_reset, std::uint64_t& body_sequence,
    std::uint64_t& cloud_sequence)
{
    int ready[2], resume[2];
    Require(::pipe(ready) == 0 && ::pipe(resume) == 0, "pipe failed");
    const pid_t child = ::fork();
    Require(child >= 0, "fork failed");
    if (child == 0)
    {
        ::close(ready[0]);
        ::close(resume[1]);
        region->magic.store(0U, std::memory_order_release);
        if (observe_reset)
        {
            ExchangeToken(ready[1], true);
            ExchangeToken(resume[0], false);
        }
        Initialize(region);
        Publish(region, 200);
        ExchangeToken(ready[1], true);
        ExchangeToken(resume[0], false);
        ::_exit(0);
    }
    ::close(ready[1]);
    ::close(resume[0]);
    if (observe_reset)
    {
        ExchangeToken(ready[0], false);
        uav_navigation_shm::PoseRecord body, sensor;
        std::vector<uav_navigation_shm::PointXYZ> points;
        Require(!reader.ReadBody(body_sequence, body), "reset body accepted");
        Require(!reader.ReadCloud(cloud_sequence, sensor, points), "reset cloud accepted");
        ExchangeToken(resume[1], true);
    }
    ExchangeToken(ready[0], false);
    CheckRecords(reader, body_sequence, cloud_sequence, 200);
    Require(reader.GetWriterPid() == static_cast<std::uint32_t>(child), "new writer not detected");
    ExchangeToken(resume[1], true);
    int status = 0;
    Require(::waitpid(child, &status, 0) == child && WIFEXITED(status) && WEXITSTATUS(status) == 0,
        "writer failed");
    ::close(ready[0]);
    ::close(resume[1]);
}
} // namespace

int main()
{
    const std::string name = "/scan-navigation-shm-test-" + std::to_string(::getpid());
    ::shm_unlink(name.c_str());
    int fd = -1;
    uav_navigation_shm::SharedRegion* region = nullptr;
    try
    {
        const auto started = std::chrono::steady_clock::now();
        uav_navigation_shm::Reader reader(name);
        std::uint64_t body_sequence = 0U, cloud_sequence = 0U;
        uav_navigation_shm::PoseRecord body, sensor;
        std::vector<uav_navigation_shm::PointXYZ> points;
        Require(!reader.ReadBody(body_sequence, body), "missing writer produced body");
        Require(!reader.ReadCloud(cloud_sequence, sensor, points), "missing writer produced cloud");
        Require(std::chrono::steady_clock::now() - started < std::chrono::milliseconds(500),
            "reader blocked waiting for writer");

        fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        Require(fd >= 0, "create failed");
        Require(!reader.ReadBody(body_sequence, body), "zero-size region accepted");
        Require(::ftruncate(fd, sizeof(uav_navigation_shm::SharedRegion)) == 0, "resize failed");
        void* address = ::mmap(nullptr, sizeof(uav_navigation_shm::SharedRegion),
            PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        Require(address != MAP_FAILED, "writer mmap failed");
        region = static_cast<uav_navigation_shm::SharedRegion*>(address);
        Require(!reader.ReadBody(body_sequence, body), "uninitialized header accepted");
        Initialize(region);
        region->version = uav_navigation_shm::kVersion + 1U;
        Require(!reader.ReadCloud(cloud_sequence, sensor, points), "wrong version accepted");
        region->version = uav_navigation_shm::kVersion;
        Publish(region, 100);
        CheckRecords(reader, body_sequence, cloud_sequence, 100);
        VerifyWriterRestart(reader, region, true, body_sequence, cloud_sequence);
        VerifyWriterRestart(reader, region, false, body_sequence, cloud_sequence);

        ::munmap(region, sizeof(uav_navigation_shm::SharedRegion));
        ::close(fd);
        ::shm_unlink(name.c_str());
        std::cout
            << "PASS: missing/late writer, initializing/invalid header, duplicate suppression, "
                "writer restart with and without observing reset\n";
        return 0;
    }
    catch (const std::exception& error)
    {
        if (region)
            ::munmap(region, sizeof(uav_navigation_shm::SharedRegion));
        if (fd >= 0)
            ::close(fd);
        ::shm_unlink(name.c_str());
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}

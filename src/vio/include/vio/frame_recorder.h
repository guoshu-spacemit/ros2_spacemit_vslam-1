/**
 * @file frame_recorder.h
 * @brief Record camera frames off the VIO processing thread.
 */
#ifndef FRAME_RECORDER_H
#define FRAME_RECORDER_H

#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace vio
{
struct FrameRecord
{
    std::uint32_t source_frame_index{0};
    std::int64_t image_timestamp_ns{0};
    std::int64_t estimate_timestamp_ns{0};
    enum class Status
    {
        kOk,
        kInvalidPose,
        kTrackError
    } status{Status::kTrackError};
    std::array<double, 3> translation{};
    std::array<double, 4> quaternion_xyzw{};
    double track_duration_ms{0};
};

// One tracking producer; file I/O and formatting belong exclusively to the worker.
class FrameRecorder
{
public:
    /**
    * Start a recording with a nonzero queue capacity and the supplied frame labels.
    * Existing CSV or summary files are rejected unless rotate_existing is true.
    * Rotation archives regular files only and throws if no unused pair is available.
    */
    FrameRecorder(const std::string& path, std::size_t capacity, const std::string& world_frame,
        const std::string& rig_frame, bool rotate_existing = false);
    ~FrameRecorder();
    FrameRecorder(const FrameRecorder&) = delete;
    FrameRecorder& operator=(const FrameRecorder&) = delete;
    bool Enqueue(const FrameRecord& record) noexcept;

    std::uint64_t Dropped() const { return dropped_.load(); }

    bool Failed() const { return failed_.load(); }

private:
    void Run() noexcept;
    std::string summary_path_;
    std::unique_ptr<std::FILE, int (*)(std::FILE*)> output_{nullptr, std::fclose};
    std::vector<FrameRecord> queue_;
    std::mutex mutex_;
    std::condition_variable ready_;
    std::size_t head_{0};
    std::size_t size_{0};
    bool stopping_{false};
    std::atomic<std::uint64_t> dropped_{0};
    std::atomic<bool> failed_{false};
    std::uint64_t written_{0};
    std::thread worker_;
};
}  // namespace vio

#endif  // FRAME_RECORDER_H

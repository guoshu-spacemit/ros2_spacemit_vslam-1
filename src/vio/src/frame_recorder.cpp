/**
 * @file frame_recorder.cpp
 * @brief Record image-time VIO observations and replay metadata.
 */
#include "vio/frame_recorder.h"

#include <cerrno>
#include <cinttypes>
#include <fcntl.h>
#include <filesystem>  // NOLINT(build/c++17): This target requires C++17.
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <sys/file.h>
#include <system_error>

namespace vio
{
namespace
{
constexpr int kMaxArchives = 99;
constexpr const char* kSummarySuffix = ".summary.json";

bool HasRegularRecord(const std::string& path)
{
    // symlink_status also detects dangling links. Never archive a link or device.
    const auto status = std::filesystem::symlink_status(path);
    if (!std::filesystem::exists(status))
        return false;
    if (!std::filesystem::is_regular_file(status))
        throw std::runtime_error("Expected a regular VIO record file: " + path);
    return true;
}

bool HasDirectoryEntry(const std::string& path)
{
    return std::filesystem::exists(std::filesystem::symlink_status(path));
}

void MoveWithoutReplacement(const std::string& source, const std::string& target)
{
    // The existence check alone cannot protect against a concurrent writer.
    if (::renameat2(AT_FDCWD, source.c_str(), AT_FDCWD, target.c_str(), RENAME_NOREPLACE) != 0)
        throw std::system_error(errno, std::generic_category(), "Cannot archive " + source);
}

/** Keep matching CSV and summary files together, including a run interrupted before summary. */
void PrepareRecordPaths(const std::string& path, const std::string& summary, bool rotate_existing)
{
    const bool has_csv = HasRegularRecord(path);
    const bool has_summary = HasRegularRecord(summary);
    if (!has_csv && !has_summary)
        return;
    if (!rotate_existing)
        throw std::runtime_error("VIO record or summary already exists: " + path);

    // A second process must not rotate a live recorder's output.
    const auto& existing = has_csv ? path : summary;
    std::unique_ptr<std::FILE, int (*)(std::FILE*)> previous(
        std::fopen(existing.c_str(), "re"), std::fclose);
    if (!previous || ::flock(::fileno(previous.get()), LOCK_EX | LOCK_NB) != 0)
        throw std::runtime_error("Cannot lock previous VIO record: " + existing);

    for (int index = 1; index <= kMaxArchives; ++index)
    {
        const auto archive = path + "." + std::to_string(index) + ".bak";
        const auto archived_summary = archive + kSummarySuffix;
        if (HasDirectoryEntry(archive) || HasDirectoryEntry(archived_summary))
            continue;
        if (has_csv)
            MoveWithoutReplacement(path, archive);
        if (has_summary)
        {
            try
            {
                MoveWithoutReplacement(summary, archived_summary);
            }
            catch (...)
            {
                if (has_csv)
                    MoveWithoutReplacement(archive, path);
                throw;
            }
        }
        std::fprintf(stderr, "[vio] archived previous recording: %s\n", archive.c_str());
        return;
    }
    throw std::runtime_error("No unused VIO recording archive slots: " + path);
}
}  // namespace

FrameRecorder::FrameRecorder(const std::string& path, std::size_t capacity,
    const std::string& world_frame, const std::string& rig_frame, bool rotate_existing)
    : summary_path_(path + kSummarySuffix), queue_(capacity)
{
    if (capacity == 0)
        throw std::runtime_error("VIO record queue capacity is zero");
    PrepareRecordPaths(path, summary_path_, rotate_existing);
    // Exclusive creation also rejects a symlink introduced after the preflight.
    output_.reset(std::fopen(path.c_str(), "wxe"));
    if (!output_ || ::flock(::fileno(output_.get()), LOCK_EX | LOCK_NB) != 0)
        throw std::runtime_error("Cannot create VIO record file: " + path);
    if (std::fprintf(output_.get(),
            "# world_frame=%s rig_frame=%s pose=world_from_rig quaternion=xyzw\n"
            "source_frame_index,image_timestamp_ns,estimate_timestamp_ns,status,"
            "tx,ty,tz,qx,qy,qz,qw,track_duration_ms\n",
            world_frame.c_str(), rig_frame.c_str()) < 0 ||
        std::fflush(output_.get()) != 0)
        throw std::runtime_error("Cannot write VIO record header: " + path);
    worker_ = std::thread(&FrameRecorder::Run, this);
}

FrameRecorder::~FrameRecorder()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_ = true;
    }
    ready_.notify_one();
    worker_.join();
}

bool FrameRecorder::Enqueue(const FrameRecord& record) noexcept
{
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock() || failed_.load() || size_ == queue_.size())
    {
        ++dropped_;
        return false;
    }
    queue_[(head_ + size_) % queue_.size()] = record;
    ++size_;
    lock.unlock();
    ready_.notify_one();
    return true;
}

void FrameRecorder::Run() noexcept
{
    try
    {
        for (;;)
        {
            std::array<FrameRecord, 128> batch;
            std::size_t count = 0;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                ready_.wait(lock, [this] { return stopping_ || size_ > 0; });
                if (size_ == 0 && stopping_)
                    break;
                while (size_ > 0 && count < batch.size())
                {
                    batch[count++] = queue_[head_];
                    head_ = (head_ + 1) % queue_.size();
                    --size_;
                }
            }
            std::ostringstream rows;
            rows.exceptions(std::ios::failbit | std::ios::badbit);
            rows << std::setprecision(17);
            for (std::size_t i = 0; i < count; ++i)
            {
                const auto& record = batch[i];
                const char* status = record.status == FrameRecord::Status::kOk ? "ok"
                    : record.status == FrameRecord::Status::kInvalidPose       ? "invalid_pose"
                                                                                : "track_error";
                rows << record.source_frame_index << ',' << record.image_timestamp_ns << ','
                    << record.estimate_timestamp_ns << ',' << status;
                if (record.status == FrameRecord::Status::kOk)
                {
                    for (double value : record.translation)
                        rows << ',' << value;
                    for (double value : record.quaternion_xyzw)
                        rows << ',' << value;
                }
                else
                    rows << ",,,,,,,";
                rows << ',' << record.track_duration_ms << '\n';
            }
            const auto bytes = rows.str();
            if (std::fwrite(bytes.data(), 1, bytes.size(), output_.get()) != bytes.size() ||
                std::fflush(output_.get()) != 0)
                throw std::runtime_error("VIO record write failed");
            written_ += count;
        }
    }
    catch (...)
    {
        failed_ = true;
    }
    // Delay summary creation until the worker drains. A crash leaves no valid
    // summary, and a file or link placed here mid-run must remain untouched.
    auto* summary = std::fopen(summary_path_.c_str(), "wxe");
    if (std::fclose(output_.release()) != 0)
        failed_ = true;
    if (!summary)
    {
        std::fprintf(stderr, "[vio] cannot create summary: %s\n", summary_path_.c_str());
        failed_ = true;
        return;
    }
    const int result = std::fprintf(summary,
        "{\"written\":%" PRIu64 ",\"dropped\":%" PRIu64 ",\"write_failed\":%s}\n", written_,
        dropped_.load(), failed_.load() ? "true" : "false");
    if (std::fclose(summary) != 0 || result < 0)
        failed_ = true;
}
}  // namespace vio

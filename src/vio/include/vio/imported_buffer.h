/**
 * @file imported_buffer.h
 * @brief Own imported camera buffers while VIO reads their image planes.
 */
#ifndef IMPORTED_BUFFER_H
#define IMPORTED_BUFFER_H

#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/sys_api.h>
#include <sys/vb_api.h>

#include <algorithm>
#include <cerrno>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include <mpp_msgs/msg/mpp_video_frame_desc.hpp>
#include <rclcpp/rclcpp.hpp>

#include "vio/dma_import_audit.h"
#include "vio/localization_history.h"

// One imported camera DMA buffer and a validated copy of its luma plane.
namespace vio
{

struct MppImportOps
{
    rclcpp::Logger logger;

    int Import(std::uint64_t token, UL* handle) const { return VB_Import(token, handle); }

    int Release(UL handle) const { return VB_ReleaseBuffer(handle); }

    void ReleaseError(int result) const noexcept
    {
        RCLCPP_ERROR(logger, "VIO VB_ReleaseBuffer failed: result=%d", result);
    }
};

class ImportedBuffer
{
public:
    ImportedBuffer(
        std::uint64_t token, std::shared_ptr<DmaImportAudit> audit, const rclcpp::Logger& logger)
        : audit_(std::move(audit)), reference_(token, audit_, MppImportOps{logger})
    {
        if (VB_GetVirAddr(reference_.GetHandle(), &address_) != 0 || address_ == nullptr)
        {
            ++audit_->map_errors;
            throw std::runtime_error("VB_GetVirAddr failed");
        }
    }

    ImportedBuffer(const ImportedBuffer&) = delete;
    ImportedBuffer& operator=(const ImportedBuffer&) = delete;

    const std::uint8_t* Address() const { return static_cast<const std::uint8_t*>(address_); }

    std::vector<std::uint8_t> CopyY(const mpp_msgs::msg::MppVideoFrameDesc& frame) const
    {
        S32 fd = -1;
        U64 physical = 0;
        struct stat info{};
        const auto stride = frame.plane_stride[0];
        const auto extent =
            static_cast<std::uint64_t>(stride) * (frame.height ? frame.height - 1 : 0) +
            frame.width;
        if (VB_GetDmaBufFd(reference_.GetHandle(), &fd) != 0 || fd < 0 || fstat(fd, &info) != 0 ||
            info.st_size <= 0 || frame.version != 1 || frame.plane_num != 2 ||
            frame.pixel_format != MPP_PIXEL_FORMAT_NV12 ||
            frame.compress_mode != COMPRESS_MODE_NONE || !frame.width || !frame.height ||
            (frame.width & 1U) || (frame.height & 1U) || stride < frame.width ||
            extent > frame.plane_size[0] || extent > frame.plane_size_valid[0] ||
            extent > frame.total_size || VB_GetPhyAddr(reference_.GetHandle(), &physical) != 0 ||
            frame.plane_phy_addr[0] != physical)
        {
            ++audit_->map_errors;
            throw std::runtime_error("Cannot validate localization DMA Y plane");
        }
        const auto sync = [this, fd](std::uint64_t flags, bool start)
        {
            if (start)
                ++audit_->cache_start_calls;
            else
                ++audit_->cache_end_calls;
            dma_buf_sync request{};
            request.flags = flags;
            int result;
            do
            {
                result = ioctl(fd, DMA_BUF_IOCTL_SYNC, &request);
            } while (result < 0 && errno == EINTR);
            if (result != 0)
            {
                if (start)
                    ++audit_->cache_start_errors;
                else
                    ++audit_->cache_end_errors;
            }
            return result;
        };
        if (sync(DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ, true) != 0)
            throw std::runtime_error("Localization DMA READ START failed");
        std::vector<std::uint8_t> pixels;
        try
        {
            pixels = LocalizationCopyY(Address(), frame.width, frame.height, stride,
                std::min<std::size_t>(info.st_size, frame.total_size));
        }
        catch (...)
        {
            (void)sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ, false);
            throw;
        }
        if (sync(DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ, false) != 0)
            throw std::runtime_error("Localization DMA READ END failed");
        ++audit_->copies;
        return pixels;
    }

private:
    std::shared_ptr<DmaImportAudit> audit_;
    AuditedImportReference<UL, MppImportOps> reference_;
    void* address_{nullptr};
};

}  // namespace vio

#endif  // IMPORTED_BUFFER_H

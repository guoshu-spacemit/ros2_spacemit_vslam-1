/**
 * @file embedded_metadata_test.cpp
 * @brief Test the gray and white encodings of stereo exposure and IMU metadata.
 */
#include "spacemit_camera/embedded_metadata.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <stdexcept>

namespace
{

constexpr std::uint32_t kWidth = 160;
constexpr std::uint32_t kHeight = 768;
constexpr std::uint32_t kCellSize = 8;
constexpr std::uint8_t kGray = 190;
constexpr std::uint8_t kWhite = 255;
using Image = std::array<std::uint8_t, kWidth * kHeight>;

// Protocol 1 with one IMU sample. Bytes are big-endian and each byte is sent LSB first.
constexpr std::array<std::uint8_t, 32> kPacket = {
    0x10,
    0x11,
    0,
    0,
    0,
    0,
    0,
    0,
    0x01,
    0x02,
    0x03,
    0x04,
    0x01,
    0x02,
    0x04,
    0x05,
    0x01,
    0x02,
    0x03,
    0x0f,
    0,
    1,
    0,
    2,
    0,
    3,
    0,
    4,
    0,
    5,
    0,
    6,
};

Image MakeImage(std::uint8_t one)
{
    Image image;
    image.fill(kWhite);
    for (std::size_t i = 0; i < kPacket.size(); ++i)
    {
        const auto row = (i / 2) * kCellSize;
        for (std::size_t bit = 0; bit < 8; ++bit)
        {
            const auto column = 16 + ((i % 2) * 8 + bit) * kCellSize;
            const auto level = (kPacket[i] & (1U << bit)) ? one : 0;
            for (std::size_t j = 0; j < kCellSize; ++j)
                std::fill_n(image.data() + (row + j) * kWidth + column, kCellSize, level);
        }
    }
    return image;
}

bool CanDecode(const Image& image, camera_sdk::EmbeddedMetadata& metadata)
{
    const camera_sdk::LumaView view{image.data(), kWidth, kHeight, kWidth, 1};
    return camera_sdk::DecodeEmbeddedMetadata(view, metadata);
}

void TestSensorLevels()
{
    for (const auto level : {kGray, kWhite})
    {
        camera_sdk::EmbeddedMetadata metadata;
        if (!CanDecode(MakeImage(level), metadata) || !metadata.valid ||
            metadata.exposure_start_raw_us != 0x01020304 ||
            metadata.exposure_end_raw_us != 0x01020405 || metadata.imu_count != 1 ||
            !metadata.imu[0].valid || metadata.imu[0].timestamp_raw_us != 0x0102030f ||
            metadata.imu[0].accel_raw[0] != 1 || metadata.imu[0].gyro_raw[2] != 6)
        {
            throw std::runtime_error("exposure or IMU metadata changed with luma encoding");
        }
    }
}

void TestBlankCells()
{
    camera_sdk::EmbeddedMetadata metadata;
    auto image = MakeImage(kGray);
    // A single white cell in a gray frame indicates missing data.
    for (std::size_t i = 0; i < kCellSize; ++i)
        std::fill_n(image.data() + i * kWidth + 16 + 4 * kCellSize, kCellSize, kWhite);
    if (CanDecode(image, metadata) || metadata.valid)
        throw std::runtime_error("blank cell accepted in a gray frame");
    image.fill(kWhite);
    if (CanDecode(image, metadata) || metadata.valid)
        throw std::runtime_error("blank header interpreted as a protocol 0 frame");
}

}  // namespace

int main()
{
    TestSensorLevels();
    TestBlankCells();
    return 0;
}

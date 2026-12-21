/**
 * @file localized_map_contract.h
 * @brief Validate map transforms and gate output on localization state.
 */
#ifndef LOCALIZED_MAP_CONTRACT_H
#define LOCALIZED_MAP_CONTRACT_H

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace navigation_bridge
{

inline void ValidateMapTransform(const std::vector<double>& matrix)
{
    if (matrix.size() != 16U)
        throw std::invalid_argument("map_from_native_map_row_major16 requires 16 values");
    for (double value : matrix)
        if (!std::isfinite(value))
            throw std::invalid_argument("map transform must be finite");
    for (std::size_t index = 12U; index < 16U; ++index)
        if (std::abs(matrix[index] - (index == 15U ? 1.0 : 0.0)) > 1.0e-6)
            throw std::invalid_argument("map transform has an invalid homogeneous row");
    for (std::size_t row = 0U; row < 3U; ++row)
        for (std::size_t other = 0U; other < 3U; ++other)
        {
            double dot = 0.0;
            for (std::size_t column = 0U; column < 3U; ++column)
                dot += matrix[4U * row + column] * matrix[4U * other + column];
            if (std::abs(dot - (row == other ? 1.0 : 0.0)) > 1.0e-5)
                throw std::invalid_argument("map transform rotation must be orthonormal");
        }
    const double determinant = matrix[0] * (matrix[5] * matrix[10] - matrix[6] * matrix[9]) -
        matrix[1] * (matrix[4] * matrix[10] - matrix[6] * matrix[8]) +
        matrix[2] * (matrix[4] * matrix[9] - matrix[5] * matrix[8]);
    if (std::abs(determinant - 1.0) > 1.0e-5)
        throw std::invalid_argument("map transform rotation must be right handed");
}

// Call under the bridge's pairing/output mutex. The generation also guards a
// projection already running when native localization is reset or retried.
class LocalizedMapGate
{
public:
    using Clock = std::chrono::steady_clock;

    void GetStatus(const std::string& message)
    {
        const auto end = message.find_first_of(": \t\r\n");
        const bool localized = message.substr(0U, end) == "LOCALIZED";
        if (!localized || !localized_)
        {
            ++generation_;
            last_timestamp_ = 0;
        }
        localized_ = localized;
    }

    bool Admit(std::int64_t timestamp, const std::string& frame, const std::string& expected_frame)
    {
        if (!localized_ || frame != expected_frame || timestamp <= last_timestamp_)
            return false;
        last_timestamp_ = timestamp;
        return true;
    }

    bool Current(std::uint64_t generation, Clock::time_point received, Clock::time_point now,
        std::chrono::milliseconds maximum_age) const
    {
        return localized_ && generation == generation_ && now >= received &&
            now - received <= maximum_age;
    }

    bool IsLocalized() const { return localized_; }

    std::uint64_t Generation() const { return generation_; }

private:
    bool localized_{false};
    std::uint64_t generation_{0U};
    std::int64_t last_timestamp_{0};
};

}  // namespace navigation_bridge

#endif  // LOCALIZED_MAP_CONTRACT_H

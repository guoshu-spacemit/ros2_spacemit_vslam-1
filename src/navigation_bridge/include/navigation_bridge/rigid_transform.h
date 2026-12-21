/**
 * @file rigid_transform.h
 * @brief Compose and invert rigid transforms in the navigation frame convention.
 */
#ifndef RIGID_TRANSFORM_H
#define RIGID_TRANSFORM_H

#include <array>
#include <cstddef>

namespace navigation_bridge
{

struct Transform
{
    std::array<double, 9> rotation{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    std::array<double, 3> translation{0.0, 0.0, 0.0};
};

inline Transform Compose(const Transform& left, const Transform& right)
{
    Transform result;
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            result.rotation[static_cast<std::size_t>(row * 3 + column)] =
                left.rotation[static_cast<std::size_t>(row * 3)] *
                    right.rotation[static_cast<std::size_t>(column)] +
                left.rotation[static_cast<std::size_t>(row * 3 + 1)] *
                    right.rotation[static_cast<std::size_t>(3 + column)] +
                left.rotation[static_cast<std::size_t>(row * 3 + 2)] *
                    right.rotation[static_cast<std::size_t>(6 + column)];
        }
        result.translation[static_cast<std::size_t>(row)] =
            left.rotation[static_cast<std::size_t>(row * 3)] * right.translation[0] +
            left.rotation[static_cast<std::size_t>(row * 3 + 1)] * right.translation[1] +
            left.rotation[static_cast<std::size_t>(row * 3 + 2)] * right.translation[2] +
            left.translation[static_cast<std::size_t>(row)];
    }
    return result;
}

inline Transform Inverse(const Transform& transform)
{
    Transform result;
    result.rotation = {transform.rotation[0], transform.rotation[3], transform.rotation[6],
        transform.rotation[1], transform.rotation[4], transform.rotation[7], transform.rotation[2],
        transform.rotation[5], transform.rotation[8]};
    for (int row = 0; row < 3; ++row)
    {
        result.translation[static_cast<std::size_t>(row)] =
            -(result.rotation[static_cast<std::size_t>(row * 3)] * transform.translation[0] +
                result.rotation[static_cast<std::size_t>(row * 3 + 1)] * transform.translation[1] +
                result.rotation[static_cast<std::size_t>(row * 3 + 2)] * transform.translation[2]);
    }
    return result;
}

inline Transform SensorTfPose(bool from_base, const Transform& world_from_depth,
    const Transform& base_from_left, const Transform& left_from_depth)
{
    return from_base ? Compose(base_from_left, left_from_depth) : world_from_depth;
}

}  // namespace navigation_bridge

#endif  // RIGID_TRANSFORM_H

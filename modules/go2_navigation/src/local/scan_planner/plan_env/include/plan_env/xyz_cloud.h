/**
 * @file xyz_cloud.h
 * @brief Read and write XYZ fields in ROS point cloud messages.
 */
#ifndef XYZ_CLOUD_H
#define XYZ_CLOUD_H

#include <array>
#include <cstring>
#include <string>
#include <vector>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace plan_env
{
inline sensor_msgs::msg::PointCloud2 MakeXyzCloudTemplate(const std::string& frame_id)
{
    sensor_msgs::msg::PointCloud2 message;
    message.header.frame_id = frame_id;
    message.height = 1U;
    message.is_bigendian = false;
    message.point_step = 3U * sizeof(float);
    message.is_dense = true;
    message.fields.resize(3U);
    const std::array<const char*, 3> names{"x", "y", "z"};
    for (std::size_t index = 0; index < names.size(); ++index)
    {
        message.fields[index].name = names[index];
        message.fields[index].offset = static_cast<std::uint32_t>(index * sizeof(float));
        message.fields[index].datatype = sensor_msgs::msg::PointField::FLOAT32;
        message.fields[index].count = 1U;
    }
    return message;
}

inline void PackXyzCloud(sensor_msgs::msg::PointCloud2& message,
    const std::vector<std::array<float, 3>>& points, const builtin_interfaces::msg::Time& stamp)
{
    static_assert(sizeof(std::array<float, 3>) == 12U);
    message.header.stamp = stamp;
    message.width = static_cast<std::uint32_t>(points.size());
    message.row_step = message.width * message.point_step;
    message.data.resize(message.row_step);
    if (!points.empty())
        std::memcpy(message.data.data(), points.data(), message.data.size());
}

inline sensor_msgs::msg::PointCloud2 MakeXyzCloud(const std::vector<std::array<float, 3>>& points,
    const std::string& frame_id, const builtin_interfaces::msg::Time& stamp)
{
    auto message = MakeXyzCloudTemplate(frame_id);
    PackXyzCloud(message, points, stamp);
    return message;
}
} // namespace plan_env

#endif // XYZ_CLOUD_H

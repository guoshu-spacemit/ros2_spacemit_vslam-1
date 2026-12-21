/**
 * @file map_visualizer.cpp
 * @brief Publish point clouds from the shared SCAN occupancy grid.
 */
#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "plan_env/map_visualization_clouds.h"
#include "plan_env/xyz_cloud.h"

namespace
{
namespace map_visualization = plan_env::map_visualization;
using Cloud = sensor_msgs::msg::PointCloud2;

class MapVisualizer : public rclcpp::Node
{
public:
    MapVisualizer()
        : rclcpp::Node("scan_map_visualizer"),
            reader_(declare_parameter<std::string>("grid_map.visualization_shm_name"))
    {
        const auto frame_id = declare_parameter<std::string>("grid_map.frame_id", "world");
        occupancy_message_ = plan_env::MakeXyzCloudTemplate(frame_id);
        inflated_message_ = plan_env::MakeXyzCloudTemplate(frame_id);
        occupancy_pub_ = create_publisher<Cloud>("grid_map/occupancy", rclcpp::SensorDataQoS());
        inflated_pub_ =
            create_publisher<Cloud>("grid_map/occupancy_inflate", rclcpp::SensorDataQoS());
        timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { PublishMaps(); });
    }

private:
    void PublishMaps()
    {
        const bool show_occupied = occupancy_pub_->get_subscription_count() > 0;
        const bool show_inflated = inflated_pub_->get_subscription_count() > 0;
        if (!show_occupied && !show_inflated)
        {
            reader_.Close();
            return;
        }
        bool map_changed = false;
        if (!reader_.Read([&](const map_visualization::SnapshotView& snapshot)
                { map_changed = cloud_cache_.Update(snapshot); }))
            return;

        // Only changed blocks are read from the slot. Gathering points and publishing
        // work on buffers owned by this process.
        const bool rebuild =
            map_changed || last_occupied_ != show_occupied || last_inflated_ != show_inflated;
        if (rebuild)
            cloud_cache_.Build(occupancy_, inflated_, show_occupied, show_inflated);
        last_occupied_ = show_occupied;
        last_inflated_ = show_inflated;
        const auto stamp = now();
        if (show_occupied)
        {
            if (rebuild)
                plan_env::PackXyzCloud(occupancy_message_, occupancy_, stamp);
            else
                occupancy_message_.header.stamp = stamp;
            occupancy_pub_->publish(occupancy_message_);
        }
        if (show_inflated)
        {
            if (rebuild)
                plan_env::PackXyzCloud(inflated_message_, inflated_, stamp);
            else
                inflated_message_.header.stamp = stamp;
            inflated_pub_->publish(inflated_message_);
        }
    }

    map_visualization::Reader reader_;
    map_visualization::CloudCache cloud_cache_;
    bool last_occupied_{false};
    bool last_inflated_{false};
    Cloud occupancy_message_;
    Cloud inflated_message_;
    std::vector<map_visualization::Point> occupancy_;
    std::vector<map_visualization::Point> inflated_;
    rclcpp::Publisher<Cloud>::SharedPtr occupancy_pub_;
    rclcpp::Publisher<Cloud>::SharedPtr inflated_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};
} // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MapVisualizer>());
    rclcpp::shutdown();
    return 0;
}

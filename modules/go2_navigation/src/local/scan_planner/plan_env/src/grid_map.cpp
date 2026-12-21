/**
 * @file grid_map.cpp
 * @brief Build the local occupancy map from synchronized odometry and sensor data.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Inherit the ROS domain for native DDS by default.
 * Moved map visualization to a shared-memory process on 2026-12-09.
 * Includes code from EGO-Planner (GPLv3).
 */
#include "plan_env/grid_map.h"
#include "plan_env/xyz_cloud.h"

#ifdef PLAN_ENV_USE_RVV
#include "grid_map_rvv.h"
#endif
#include <array>
#include <cmath>
#include <cstring>
#include <limits>
#include <string>
#include <sensor_msgs/msg/point_field.hpp>

namespace
{
// Occupancy updates accumulate probability ratios in log space.
template <typename T>
auto LogOdds(T probability)
{
    return log(probability / (1 - probability));
}

template <typename T>
void LoadParameter(rclcpp::Node* node, const std::string& name, T& value, const T& default_value)
{
    if (!node->has_parameter(name))
        node->declare_parameter<T>(name, default_value);
    node->get_parameter(name, value);
}

bool IsHostBigEndian()
{
    const std::uint16_t value = 0x0102U;
    return *reinterpret_cast<const std::uint8_t*>(&value) == 0x01U;
}

std::uint32_t ByteSwap32(std::uint32_t value)
{
    return ((value & 0x000000FFU) << 24U) | ((value & 0x0000FF00U) << 8U) |
        ((value & 0x00FF0000U) >> 8U) | ((value & 0xFF000000U) >> 24U);
}

bool ReadFloat32(const sensor_msgs::msg::PointCloud2& message, std::size_t offset, float& value)
{
    if (offset + sizeof(float) > message.data.size())
        return false;
    std::uint32_t bits = 0U;
    std::memcpy(&bits, message.data.data() + offset, sizeof(bits));
    if (message.is_bigendian != IsHostBigEndian())
        bits = ByteSwap32(bits);
    std::memcpy(&value, &bits, sizeof(value));
    return true;
}

builtin_interfaces::msg::Time TimeFromNanoseconds(std::int64_t timestamp)
{
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<std::int32_t>(timestamp / 1000000000LL);
    stamp.nanosec = static_cast<std::uint32_t>(timestamp % 1000000000LL);
    return stamp;
}

nav_msgs::msg::Odometry::SharedPtr MakeSharedMemoryOdometry(
    const uav_navigation_shm::PoseRecord& record, const std::string& frame,
    const std::string& child_frame)
{
    auto message = std::make_shared<nav_msgs::msg::Odometry>();
    message->header.stamp = TimeFromNanoseconds(record.stamp_ns);
    message->header.frame_id = frame;
    message->child_frame_id = child_frame;
    message->pose.pose.position.x = record.position[0];
    message->pose.pose.position.y = record.position[1];
    message->pose.pose.position.z = record.position[2];
    message->pose.pose.orientation.x = record.orientation_xyzw[0];
    message->pose.pose.orientation.y = record.orientation_xyzw[1];
    message->pose.pose.orientation.z = record.orientation_xyzw[2];
    message->pose.pose.orientation.w = record.orientation_xyzw[3];
    return message;
}

sensor_msgs::msg::PointCloud2::SharedPtr MakeSharedMemoryCloud(
    const std::vector<uav_navigation_shm::PointXYZ>& points, std::int64_t timestamp)
{
    auto message = std::make_shared<sensor_msgs::msg::PointCloud2>();
    message->header.stamp = TimeFromNanoseconds(timestamp);
    message->header.frame_id = "depth_camera_frame";
    message->height = 1U;
    message->width = static_cast<std::uint32_t>(points.size());
    message->is_bigendian = false;
    message->point_step = sizeof(uav_navigation_shm::PointXYZ);
    message->row_step = message->width * message->point_step;
    message->is_dense = true;
    message->fields.resize(3U);
    const std::array<const char*, 3> names{"x", "y", "z"};
    for (std::size_t index = 0; index < names.size(); ++index)
    {
        message->fields[index].name = names[index];
        message->fields[index].offset = static_cast<std::uint32_t>(index * sizeof(float));
        message->fields[index].datatype = sensor_msgs::msg::PointField::FLOAT32;
        message->fields[index].count = 1U;
    }
    message->data.resize(points.size() * sizeof(uav_navigation_shm::PointXYZ));
    if (!points.empty())
        std::memcpy(message->data.data(), points.data(), message->data.size());
    return message;
}
} // namespace

GridMap::~GridMap()
{
    cloud_dds_sub_.reset();
    body_pose_dds_sub_.reset();
    {
        std::lock_guard<std::mutex> lock(dds_input_mutex_);
        sensor_worker_stop_ = true;
    }
    dds_input_cv_.notify_one();
    if (sensor_worker_.joinable())
        sensor_worker_.join();
    {
        std::lock_guard<std::mutex> lock(dds_input_mutex_);
        visualization_stop_ = true;
    }
    visualization_cv_.notify_one();
    if (visualization_worker_.joinable())
        visualization_worker_.join();
}

void GridMap::InitMap(rclcpp::Node* node)
{
    node_ = node;

    /* get parameter */
    double x_size, y_size, z_size;
    LoadParameter(node_, "grid_map.resolution", mp_.resolution_, -1.0);
    LoadParameter(node_, "grid_map.sliding_map_size_x", x_size, -1.0);
    LoadParameter(node_, "grid_map.sliding_map_size_y", y_size, -1.0);
    LoadParameter(node_, "grid_map.sliding_map_size_z", z_size, -1.0);
    LoadParameter(node_, "grid_map.local_update_range_x", mp_.local_update_range_(0), x_size / 2.0);
    LoadParameter(node_, "grid_map.local_update_range_y", mp_.local_update_range_(1), y_size / 2.0);
    LoadParameter(node_, "grid_map.local_update_range_z", mp_.local_update_range_(2), z_size / 2.0);

    LoadParameter(node_, "grid_map.obstacles_inflation_z_up", mp_.obstacles_inflation_z_up, -1.0);
    LoadParameter(
        node_, "grid_map.obstacles_inflation_z_down", mp_.obstacles_inflation_z_down, -1.0);
    LoadParameter(node_, "grid_map.double_cylinder_radius", mp_.double_cylinder_radius_, -1.0);
    LoadParameter(node_, "grid_map.double_cylinder_offset", mp_.double_cylinder_offset_, 0.0);
    LoadParameter(node_, "grid_map.map_sliding_en", mp_.map_sliding_en_, true);
    LoadParameter(node_, "grid_map.map_sliding_thresh", mp_.map_sliding_thresh_, mp_.resolution_);

    LoadParameter(node_, "grid_map.fx", mp_.fx_, -1.0);
    LoadParameter(node_, "grid_map.fy", mp_.fy_, -1.0);
    LoadParameter(node_, "grid_map.cx", mp_.cx_, -1.0);
    LoadParameter(node_, "grid_map.cy", mp_.cy_, -1.0);

    LoadParameter(node_, "grid_map.depth_filter_maxdist", mp_.depth_filter_maxdist_, -1.0);
    LoadParameter(node_, "grid_map.depth_filter_mindist", mp_.depth_filter_mindist_, -1.0);
    LoadParameter(node_, "grid_map.depth_filter_margin", mp_.depth_filter_margin_, -1);
    LoadParameter(node_, "grid_map.k_depth_scaling_factor", mp_.k_depth_scaling_factor_, -1.0);
    LoadParameter(node_, "grid_map.skip_pixel", mp_.skip_pixel_, -1);

    LoadParameter(node_, "grid_map.p_hit", mp_.p_hit_, -1.0);
    LoadParameter(node_, "grid_map.p_miss", mp_.p_miss_, -1.0);
    LoadParameter(node_, "grid_map.p_min", mp_.p_min_, -1.0);
    LoadParameter(node_, "grid_map.p_max", mp_.p_max_, -1.0);
    LoadParameter(node_, "grid_map.p_occ", mp_.p_occ_, -1.0);
    LoadParameter(node_, "grid_map.max_ray_length", mp_.max_ray_length_, -0.1);

    LoadParameter(node_, "grid_map.vis_height", mp_.vis_height_, 0.3);
    LoadParameter(node_, "grid_map.show_occ_time", mp_.show_occ_time_, false);

    LoadParameter(node_, "grid_map.frame_id", mp_.frame_id_, std::string("world"));
    LoadParameter(node_, "grid_map.sliding_map_frame_id", mp_.sliding_map_frame_id_,
        std::string("sliding_map"));
    LoadParameter(node_, "grid_map.ground_height", mp_.ground_height_, 0.0);

    LoadParameter(node_, "grid_map.sensor_type", mp_.sensor_type_, std::string("lidar"));
    LoadParameter(node_, "grid_map.cloud_is_world", mp_.cloud_is_world_, true);
    LoadParameter(node_, "grid_map.need_extrinsic", mp_.need_extrinsic_, true);
    LoadParameter(node_, "grid_map.sensor_pose_from_body", mp_.sensor_pose_from_body_, false);
    if (!node_->has_parameter("grid_map.dds_cloud_topic"))
        node_->declare_parameter<std::string>("grid_map.dds_cloud_topic", "/go2/clound");
    if (!node_->has_parameter("grid_map.dds_body_pose_topic"))
        node_->declare_parameter<std::string>("grid_map.dds_body_pose_topic", "/go2/odom");
    if (!node_->has_parameter("grid_map.dds_domain_id"))
        node_->declare_parameter<int>("grid_map.dds_domain_id",
            static_cast<int>(node_->get_node_base_interface()->get_context()->get_domain_id()));
    if (!node_->has_parameter("grid_map.dds_shared_memory_only"))
        node_->declare_parameter<bool>("grid_map.dds_shared_memory_only", false);
    LoadParameter(node_, "grid_map.use_navigation_shm", use_navigation_shm_, false);
    LoadParameter(node_, "grid_map.navigation_shm_name", navigation_shm_name_,
        std::string(uav_navigation_shm::kDefaultName));

    double lidar_x, lidar_y, lidar_z, lidar_roll, lidar_pitch, lidar_yaw;
    LoadParameter(node_, "grid_map.lidar_extrinsic.x", lidar_x, -0.01100);
    LoadParameter(node_, "grid_map.lidar_extrinsic.y", lidar_y, -0.02329);
    LoadParameter(node_, "grid_map.lidar_extrinsic.z", lidar_z, 0.04412);
    LoadParameter(node_, "grid_map.lidar_extrinsic.roll", lidar_roll, 0.0);
    LoadParameter(node_, "grid_map.lidar_extrinsic.pitch", lidar_pitch, 0.0);
    LoadParameter(node_, "grid_map.lidar_extrinsic.yaw", lidar_yaw, 0.0);
    Eigen::AngleAxisd lidar_rx(lidar_roll, Eigen::Vector3d::UnitX());
    Eigen::AngleAxisd lidar_ry(lidar_pitch, Eigen::Vector3d::UnitY());
    Eigen::AngleAxisd lidar_rz(lidar_yaw, Eigen::Vector3d::UnitZ());
    mp_.lidar_extrinsic_.setIdentity();
    mp_.lidar_extrinsic_.block<3, 3>(0, 0) = (lidar_rz * lidar_ry * lidar_rx).toRotationMatrix();
    mp_.lidar_extrinsic_.block<3, 1>(0, 3) = Eigen::Vector3d(lidar_x, lidar_y, lidar_z);

    mp_.depth_extrinsic_ << 0.0, 0.707107, 0.707107, -0.15170, -1.0, 0.000000, 0.000000, 0.00000,
        0.0, -0.707107, 0.707107, 0.07510, 0.0, 0.000000, 0.000000, 1.00000;

    if (mp_.sensor_type_ != "lidar" && mp_.sensor_type_ != "depth")
    {
        RCLCPP_ERROR(node_->get_logger(),
            "[GridMap] invalid grid_map.sensor_type: %s; falling back to lidar",
            mp_.sensor_type_.c_str());
        mp_.sensor_type_ = "lidar";
    }

    mp_.resolution_inv_ = 1 / mp_.resolution_;
    mp_.map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_.ground_height_);
    mp_.map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

    mp_.prob_hit_log_ = LogOdds(mp_.p_hit_);
    mp_.prob_miss_log_ = LogOdds(mp_.p_miss_);
    mp_.clamp_min_log_ = LogOdds(mp_.p_min_);
    mp_.clamp_max_log_ = LogOdds(mp_.p_max_);
    mp_.min_occupancy_log_ = LogOdds(mp_.p_occ_);
    mp_.unknown_flag_ = 0.01;
    mp_.map_sliding_thresh_vox_ =
        std::max(1, static_cast<int>(std::ceil(mp_.map_sliding_thresh_ * mp_.resolution_inv_)));

    std::cout << "hit: " << mp_.prob_hit_log_ << std::endl;
    std::cout << "miss: " << mp_.prob_miss_log_ << std::endl;
    std::cout << "min log: " << mp_.clamp_min_log_ << std::endl;
    std::cout << "max: " << mp_.clamp_max_log_ << std::endl;
    std::cout << "thresh log: " << mp_.min_occupancy_log_ << std::endl;

    for (int i = 0; i < 3; ++i)
        mp_.map_voxel_num_(i) = ceil(mp_.map_size_(i) / mp_.resolution_);

    mp_.map_min_boundary_ = mp_.map_origin_;
    mp_.map_max_boundary_ = mp_.map_origin_ + mp_.map_size_;
    PosToIndex(mp_.map_origin_, mp_.map_bound_min_idx_);
    mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();
    mp_.map_origin_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ / 2;
    UpdateMapBoundaryFromIndex();

    // initialize data buffers

    int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);

    md_.occupancy_buffer_ =
        std::vector<double>(buffer_size, mp_.clamp_min_log_ - mp_.unknown_flag_);
    md_.occupancy_buffer_inflate_ = std::vector<char>(buffer_size, 0);
    md_.occupancy_buffer_inflate_cnt_ = std::vector<int>(buffer_size, 0);
    md_.cache_voxel_.reserve(std::min(buffer_size, 65536));
    RebuildInflationOffsets();

    md_.count_hit_and_miss_ = std::vector<short>(buffer_size, 0);
    md_.count_hit_ = std::vector<short>(buffer_size, 0);
    md_.flag_rayend_ = std::vector<char>(buffer_size, -1);
    md_.flag_traverse_ = std::vector<char>(buffer_size, -1);

    md_.raycast_num_ = 0;

    md_.proj_points_.resize(640 * 480 / mp_.skip_pixel_ / mp_.skip_pixel_);
    md_.proj_points_cnt = 0;

    /* init callback */
    if (mp_.sensor_type_ == "depth")
    {
        depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>();
        depth_pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>();
        depth_sub_->subscribe(node_, "depth", rmw_qos_profile_sensor_data);
        depth_pose_sub_->subscribe(node_, "sensor_pose", rmw_qos_profile_sensor_data);

        sync_image_pose_.reset(new message_filters::Synchronizer<SyncPolicyImagePose>(
            SyncPolicyImagePose(100), *depth_sub_, *depth_pose_sub_));
        sync_image_pose_->registerCallback(std::bind(
            &GridMap::DepthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
    }
    else if (mp_.sensor_type_ == "lidar")
    {
        if (!mp_.sensor_pose_from_body_)
        {
            lidar_pose_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("sensor_pose",
                rclcpp::SensorDataQoS(),
                [this](const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
                {
                    std::unique_lock<std::shared_mutex> map_lock(map_mutex_);
                    SensorPoseCallback(pose);
                });
        }
        if (use_navigation_shm_)
        {
            navigation_shm_reader_ =
                std::make_unique<uav_navigation_shm::Reader>(navigation_shm_name_);
            RCLCPP_INFO(node_->get_logger(),
                "[GridMap] POSIX SHM input name=%s writer_pid=%u capacity=%u",
                navigation_shm_name_.c_str(), navigation_shm_reader_->GetWriterPid(),
                uav_navigation_shm::kMaxPoints);
        }
        else
        {
            const auto cloud_topic = node_->get_parameter("grid_map.dds_cloud_topic").as_string();
            const auto body_pose_topic =
                node_->get_parameter("grid_map.dds_body_pose_topic").as_string();
            const auto domain =
                static_cast<uint32_t>(node_->get_parameter("grid_map.dds_domain_id").as_int());
            const bool shared_memory_only =
                node_->get_parameter("grid_map.dds_shared_memory_only").as_bool();
            dds_context_ = std::make_shared<plan_env::NativeDdsContext>(domain, shared_memory_only);
            cloud_dds_sub_ =
                std::make_unique<plan_env::NativeDdsSubscriber<sensor_msgs::msg::PointCloud2>>(
                    cloud_topic,
                    [this](auto message)
                    {
                        dds_cloud_received_.fetch_add(1, std::memory_order_relaxed);
                        {
                            std::lock_guard<std::mutex> lock(dds_input_mutex_);
                            if (latest_dds_cloud_)
                                dds_cloud_overwritten_.fetch_add(1, std::memory_order_relaxed);
                            latest_dds_cloud_ = std::move(message);
                        }
                        dds_input_cv_.notify_one();
                    },
                    domain, dds_context_);
            body_pose_dds_sub_ =
                std::make_unique<plan_env::NativeDdsSubscriber<nav_msgs::msg::Odometry>>(
                    body_pose_topic,
                    [this](auto message)
                    {
                        {
                            std::lock_guard<std::mutex> lock(dds_input_mutex_);
                            latest_dds_body_pose_ = std::move(message);
                        }
                        dds_input_cv_.notify_one();
                    },
                    domain, dds_context_);
            RCLCPP_INFO(node_->get_logger(),
                "[GridMap] native DDS input domain=%u transport=%s cloud=%s body=%s "
                "sensor_pose=%s",
                domain, shared_memory_only ? "SHM-only" : "SHM+UDP", cloud_topic.c_str(),
                body_pose_topic.c_str(),
                mp_.sensor_pose_from_body_ ? "derived-from-body" : "ROS subscription");
        }
    }

    if (mp_.sensor_type_ != "lidar")
        sliding_map_frame_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>("body_pose",
            rclcpp::SensorDataQoS(),
            std::bind(&GridMap::SlidingMapFrameCallback, this, std::placeholders::_1));

    if (mp_.sensor_type_ != "lidar")
        occ_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
            [this]
            {
                std::unique_lock<std::shared_mutex> map_lock(map_mutex_);
                UpdateOccupancyCallback();
            });
    vis_timer_ = node_->create_wall_timer(
        std::chrono::milliseconds(50), std::bind(&GridMap::VisCallback, this));

    std::string visualization_shm_name;
    LoadParameter(node_, "grid_map.visualization_shm_name", visualization_shm_name, std::string{});
    if (!visualization_shm_name.empty())
    {
        try
        {
            map_visualization_writer_ = std::make_unique<plan_env::map_visualization::Writer>(
                visualization_shm_name, md_.occupancy_buffer_.size());
        }
        catch (const std::exception& error)
        {
            RCLCPP_WARN(
                node_->get_logger(), "%s, using in-process map visualization", error.what());
        }
    }
    if (!map_visualization_writer_)
    {
        map_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
            "grid_map/occupancy", rclcpp::SensorDataQoS());
        map_inf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
            "grid_map/occupancy_inflate", rclcpp::SensorDataQoS());
    }
    sliding_map_bbox_pub_ =
        node_->create_publisher<visualization_msgs::msg::Marker>("grid_map/sliding_map_bbox", 10);

    unknown_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        "grid_map/unknown", rclcpp::SensorDataQoS());
    depth_cloud_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
        "grid_map/depth_cloud", rclcpp::SensorDataQoS());
    extrinsic_pose_pub_ =
        node_->create_publisher<nav_msgs::msg::Odometry>("grid_map/sensor_pose_extrinsic", 10);

    md_.occ_need_update_ = false;
    md_.use_cloud_update_ = false;
    md_.has_first_depth_ = false;
    md_.has_ray_pose_ = false;
    md_.has_cloud_ = false;
    md_.image_cnt_ = 0;
    md_.ray_pos_.setZero();
    md_.sliding_map_frame_pos_.setZero();
    md_.ray_q_ = Eigen::Quaterniond::Identity();

    md_.fuse_time_ = 0.0;
    md_.update_num_ = 0;
    md_.max_fuse_time_ = 0.0;
    md_.local_bound_min_ = mp_.map_bound_min_idx_;
    md_.local_bound_max_ = mp_.map_bound_max_idx_;

    if (mp_.sensor_type_ == "lidar")
        sensor_worker_ = std::thread(&GridMap::SensorWorker, this);
    visualization_worker_ = std::thread(&GridMap::VisualizationWorker, this);
}

void GridMap::UpdateMapBoundaryFromIndex()
{
    mp_.map_bound_min_idx_ = mp_.map_origin_idx_ - mp_.map_voxel_num_ / 2;
    mp_.map_bound_max_idx_ = mp_.map_bound_min_idx_ + mp_.map_voxel_num_ - Eigen::Vector3i::Ones();

    mp_.map_min_boundary_ = mp_.map_bound_min_idx_.cast<double>() * mp_.resolution_;
    mp_.map_max_boundary_ =
        (mp_.map_bound_max_idx_.cast<double>() + Eigen::Vector3d::Ones()) * mp_.resolution_;
    mp_.map_origin_ = mp_.map_min_boundary_;
    for (int dim = 0; dim < 3; ++dim)
        mp_.map_ring_min_(dim) = GetLocalIndex(mp_.map_bound_min_idx_(dim), dim);
}

void GridMap::RebuildInflationOffsets()
{
    const double double_radius = std::max(0.0, mp_.double_cylinder_radius_);
    const int inf_step_xy = ceil(double_radius / mp_.resolution_);
    const int inf_step_z_up = ceil(mp_.obstacles_inflation_z_up / mp_.resolution_);
    const int inf_step_z_down = ceil(mp_.obstacles_inflation_z_down / mp_.resolution_);

    md_.inflate_z_min_ = -inf_step_z_down;
    md_.inflate_z_max_ = inf_step_z_up;
    md_.inflate_xy_offsets_.clear();
    for (int x = -inf_step_xy; x <= inf_step_xy; ++x)
        for (int y = -inf_step_xy; y <= inf_step_xy; ++y)
        {
            Eigen::Vector2d offset_xy(x * mp_.resolution_, y * mp_.resolution_);
            if (offset_xy.norm() >= double_radius)
                continue;

            md_.inflate_xy_offsets_.emplace_back(x, y);
        }
}

void GridMap::ResetAllMapData()
{
    std::fill(md_.occupancy_buffer_.begin(), md_.occupancy_buffer_.end(),
        mp_.clamp_min_log_ - mp_.unknown_flag_);
    std::fill(md_.occupancy_buffer_inflate_.begin(), md_.occupancy_buffer_inflate_.end(), 0);
    std::fill(
        md_.occupancy_buffer_inflate_cnt_.begin(), md_.occupancy_buffer_inflate_cnt_.end(), 0);
    std::fill(md_.count_hit_and_miss_.begin(), md_.count_hit_and_miss_.end(), 0);
    std::fill(md_.count_hit_.begin(), md_.count_hit_.end(), 0);
    std::fill(md_.flag_rayend_.begin(), md_.flag_rayend_.end(), -1);
    std::fill(md_.flag_traverse_.begin(), md_.flag_traverse_.end(), -1);
    md_.cache_voxel_.clear();
    if (map_visualization_writer_)
        map_visualization_writer_->Mark(0, md_.occupancy_buffer_.size());
}

void GridMap::HashIdToGlobalIndex(int addr, Eigen::Vector3i& id_g) const
{
    Eigen::Vector3i id_l;
    id_l(0) = addr / (mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2));
    id_l(1) =
        (addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2)) / mp_.map_voxel_num_(2);
    id_l(2) = addr - id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) -
        id_l(1) * mp_.map_voxel_num_(2);

    for (int i = 0; i < 3; ++i)
    {
        const int min_l = mp_.map_ring_min_(i);
        int dist = id_l(i) - min_l;
        if (dist < 0)
            dist += mp_.map_voxel_num_(i);
        id_g(i) = mp_.map_bound_min_idx_(i) + dist;
    }
}

void GridMap::UpdateInflation(
    const Eigen::Vector3i& id, int delta, const std::vector<char>* ignore_mask)
{
    const int z_first = std::max(id.z() + md_.inflate_z_min_, mp_.map_bound_min_idx_.z());
    const int z_last = std::min(id.z() + md_.inflate_z_max_, mp_.map_bound_max_idx_.z());
    if (z_first > z_last)
        return;

    // Z is contiguous in the circular buffer. Each XY column spans at most
    // two contiguous runs, even when the map has slid across the ring boundary.
    const int z_local = GetLocalIndex(z_first, 2);
    const int size_z = mp_.map_voxel_num_.z();
    const int first_count = std::min(z_last - z_first + 1, size_z - z_local);
    const int second_count = z_last - z_first + 1 - first_count;
    const auto update_run = [&](int address, int count)
    {
        int* counts = md_.occupancy_buffer_inflate_cnt_.data() + address;
        char* flags = md_.occupancy_buffer_inflate_.data() + address;
        const char* ignored = ignore_mask ? ignore_mask->data() + address : nullptr;
#ifdef PLAN_ENV_USE_RVV
        plan_env_rvv::UpdateInflationRun(counts, flags, ignored, count, delta);
#else
        for (int i = 0; i < count; ++i)
        {
            if (ignored && ignored[i])
                continue;
            counts[i] = std::max(0, counts[i] + delta);
            flags[i] = counts[i] > 0;
        }
#endif
        if (map_visualization_writer_)
            map_visualization_writer_->Mark(address, count);
    };

    for (const auto& offset : md_.inflate_xy_offsets_)
    {
        const Eigen::Vector3i column(id.x() + offset.x(), id.y() + offset.y(), z_first);
        if (!IsInMap(column))
            continue;

        const int first_address = ToAddressInMap(column);
        update_run(first_address, first_count);
        if (second_count > 0)
            update_run(first_address - z_local, second_count);
    }
}

void GridMap::ApplyOccupancyUpdate(const Eigen::Vector3i& id, double new_log_odds)
{
    if (!IsInMap(id))
        return;

    ApplyOccupancyUpdate(id, ToAddressInMap(id), new_log_odds);
}

void GridMap::ApplyOccupancyUpdate(const Eigen::Vector3i& id, int addr, double new_log_odds)
{
    const double old_log_odds = md_.occupancy_buffer_[addr];
    const bool was_occ = old_log_odds > mp_.min_occupancy_log_;
    const bool now_occ = new_log_odds > mp_.min_occupancy_log_;

    md_.occupancy_buffer_[addr] = new_log_odds;
    if (map_visualization_writer_ &&
        (old_log_odds >= mp_.min_occupancy_log_) != (new_log_odds >= mp_.min_occupancy_log_))
        map_visualization_writer_->Mark(addr);
    if (was_occ != now_occ)
        UpdateInflation(id, now_occ ? 1 : -1);
}

void GridMap::ResetCellByAddress(int addr)
{
    Eigen::Vector3i id_g;
    HashIdToGlobalIndex(addr, id_g);
    if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
        UpdateInflation(id_g, -1);

    md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
    if (map_visualization_writer_)
        map_visualization_writer_->Mark(addr);
    md_.count_hit_[addr] = 0;
    md_.count_hit_and_miss_[addr] = 0;
    md_.flag_rayend_[addr] = -1;
    md_.flag_traverse_[addr] = -1;
}

void GridMap::ResetCellByAddressForSliding(int addr, const std::vector<char>& clear_mask)
{
    Eigen::Vector3i id_g;
    HashIdToGlobalIndex(addr, id_g);
    if (md_.occupancy_buffer_[addr] > mp_.min_occupancy_log_)
        UpdateInflation(id_g, -1, &clear_mask);
}

void GridMap::UpdateSlidingMap(const Eigen::Vector3d& center)
{
    if (!mp_.map_sliding_en_)
        return;

    Eigen::Vector3i new_origin_idx;
    PosToIndex(center, new_origin_idx);
    const Eigen::Vector3i shift_num = new_origin_idx - mp_.map_origin_idx_;
    if (shift_num.cwiseAbs().maxCoeff() < mp_.map_sliding_thresh_vox_)
        return;

    if ((shift_num.cwiseAbs().array() >= mp_.map_voxel_num_.array()).any())
    {
        ResetAllMapData();
        mp_.map_origin_idx_ = new_origin_idx;
        UpdateMapBoundaryFromIndex();
        md_.local_bound_min_ = mp_.map_bound_min_idx_;
        md_.local_bound_max_ = mp_.map_bound_max_idx_;
        return;
    }

    const int buffer_size = mp_.map_voxel_num_(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2);
    std::vector<char> clear_mask(buffer_size, 0);
    std::vector<int> clear_addrs;
    clear_addrs.reserve(buffer_size / 8);

    auto add_clear_addr = [&](const Eigen::Vector3i& id_l)
    {
        const int addr = ToAddressLocal(id_l);
        if (!clear_mask[addr])
        {
            clear_mask[addr] = 1;
            clear_addrs.push_back(addr);
        }
    };

    for (int dim = 0; dim < 3; ++dim)
    {
        const int shift = shift_num(dim);
        if (shift == 0)
            continue;

        if (shift > 0)
        {
            for (int k = 0; k < shift; ++k)
            {
                const int clear_g = mp_.map_bound_min_idx_(dim) + k;
                const int clear_l = GetLocalIndex(clear_g, dim);

                for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
                    for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
                    {
                        Eigen::Vector3i id_l;
                        id_l(dim) = clear_l;
                        id_l((dim + 1) % 3) = a;
                        id_l((dim + 2) % 3) = b;
                        add_clear_addr(id_l);
                    }
            }
        }
        else
        {
            for (int k = 0; k < -shift; ++k)
            {
                const int clear_g = mp_.map_bound_max_idx_(dim) - k;
                const int clear_l = GetLocalIndex(clear_g, dim);

                for (int a = 0; a < mp_.map_voxel_num_((dim + 1) % 3); ++a)
                    for (int b = 0; b < mp_.map_voxel_num_((dim + 2) % 3); ++b)
                    {
                        Eigen::Vector3i id_l;
                        id_l(dim) = clear_l;
                        id_l((dim + 1) % 3) = a;
                        id_l((dim + 2) % 3) = b;
                        add_clear_addr(id_l);
                    }
            }
        }
    }

    for (int addr : clear_addrs)
        ResetCellByAddressForSliding(addr, clear_mask);

    for (int addr : clear_addrs)
    {
        md_.occupancy_buffer_[addr] = mp_.clamp_min_log_ - mp_.unknown_flag_;
        md_.occupancy_buffer_inflate_cnt_[addr] = 0;
        md_.occupancy_buffer_inflate_[addr] = 0;
        if (map_visualization_writer_)
            map_visualization_writer_->Mark(addr);
        md_.count_hit_[addr] = 0;
        md_.count_hit_and_miss_[addr] = 0;
        md_.flag_rayend_[addr] = -1;
        md_.flag_traverse_[addr] = -1;
    }

    mp_.map_origin_idx_ = new_origin_idx;
    UpdateMapBoundaryFromIndex();
    BoundIndex(md_.local_bound_min_);
    BoundIndex(md_.local_bound_max_);
}

void GridMap::ResetBuffer()
{
    ResetAllMapData();
    md_.local_bound_min_ = mp_.map_bound_min_idx_;
    md_.local_bound_max_ = mp_.map_bound_max_idx_;
}

void GridMap::ResetBuffer(Eigen::Vector3d min_pos, Eigen::Vector3d max_pos)
{
    Eigen::Vector3i min_id, max_id;
    PosToIndex(min_pos, min_id);
    PosToIndex(max_pos, max_id);

    BoundIndex(min_id);
    BoundIndex(max_id);

    for (int x = min_id(0); x <= max_id(0); ++x)
        for (int y = min_id(1); y <= max_id(1); ++y)
        {
            for (int z = min_id(2); z <= max_id(2); ++z)
            {
                ResetCellByAddress(ToAddress(x, y, z));
            }
        }
}

int GridMap::SetCacheOccupancy(const Eigen::Vector3i& id, int occ)
{
    if (!IsInMap(id))
        return INVALID_IDX;

    const int addr = ToAddressInMap(id);
    CountCacheOccupancy(id, addr, occ);
    return addr;
}

void GridMap::CountCacheOccupancy(const Eigen::Vector3i& id, int addr, int occ)
{
    if (++md_.count_hit_and_miss_[addr] == 1)
        md_.cache_voxel_.push_back({id, addr});

    if (occ == 1)
        ++md_.count_hit_[addr];
}

void GridMap::ProjectDepthImage()
{
    md_.proj_points_cnt = 0;

    const int cols = md_.depth_image_cols_;
    const int rows = md_.depth_image_rows_;
    if (cols <= 0 || rows <= 0 || md_.depth_image_.size() != static_cast<std::size_t>(cols * rows))
        return;

    double depth;

    Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();

    if (!md_.has_first_depth_)
    {
        md_.has_first_depth_ = true;
        return;
    }

    Eigen::Vector3d pt_cur, pt_world;
    const double inv_factor = 1.0 / mp_.k_depth_scaling_factor_;

    for (int v = mp_.depth_filter_margin_; v < rows - mp_.depth_filter_margin_;
        v += mp_.skip_pixel_)
    {
        for (int u = mp_.depth_filter_margin_; u < cols - mp_.depth_filter_margin_;
            u += mp_.skip_pixel_)
        {
            const uint16_t raw_depth = md_.depth_image_[static_cast<std::size_t>(v * cols + u)];
            depth = raw_depth * inv_factor;

            // filter depth

            if (raw_depth == 0)
            {
                depth = mp_.max_ray_length_ + 0.1;
            }
            else if (depth < mp_.depth_filter_mindist_)
            {
                continue;
            }
            else if (depth > mp_.depth_filter_maxdist_)
            {
                depth = mp_.max_ray_length_ + 0.1;
            }

            // project to world frame
            pt_cur(0) = (u - mp_.cx_) * depth / mp_.fx_;
            pt_cur(1) = (v - mp_.cy_) * depth / mp_.fy_;
            pt_cur(2) = depth;

            pt_world = sensor_r * pt_cur + md_.ray_pos_;

            md_.proj_points_[md_.proj_points_cnt++] = pt_world;
        }
    }
}

void GridMap::RaycastProcess()
{
    if (md_.proj_points_cnt == 0)
        return;

    UpdateSlidingMap(md_.ray_pos_);

    md_.raycast_num_ += 1;

    // bounding box of updated region
    double min_x = mp_.map_max_boundary_(0);
    double min_y = mp_.map_max_boundary_(1);
    double min_z = mp_.map_max_boundary_(2);

    double max_x = mp_.map_min_boundary_(0);
    double max_y = mp_.map_min_boundary_(1);
    double max_z = mp_.map_min_boundary_(2);

    RayCaster raycaster;
    Eigen::Vector3i ray_voxel;
#ifdef PLAN_ENV_USE_RVV
    std::array<std::uint8_t, 128> inside_range;
    // Near the range boundary, retain the original norm and clipping calculation.
    const double safe_range =
        mp_.max_ray_length_ * (1.0 - 8 * std::numeric_limits<double>::epsilon());
    const double safe_range_squared = safe_range > 0.0 ? safe_range * safe_range : 0.0;
    const double fast_range_squared = std::isnormal(safe_range_squared) ? safe_range_squared : 0.0;
#endif

    for (int i = 0; i < md_.proj_points_cnt; ++i)
    {
#ifdef PLAN_ENV_USE_RVV
        const auto lane = static_cast<std::size_t>(i) % inside_range.size();
        if (lane == 0)
        {
            plan_env_rvv::ClassifyRayEndpoints(md_.proj_points_.data() + i, md_.ray_pos_,
                fast_range_squared, inside_range.data(),
                std::min(inside_range.size(), static_cast<std::size_t>(md_.proj_points_cnt - i)));
        }
#endif
        Eigen::Vector3d pt_w = md_.proj_points_[i];
        const bool inside_map = IsInMap(pt_w);
        if (!inside_map)
            pt_w = GetClosestPointInMap(pt_w, md_.ray_pos_);

        int hit = inside_map;
#ifdef PLAN_ENV_USE_RVV
        if (!inside_map || !inside_range[lane])
#endif
        {
            const double length = (pt_w - md_.ray_pos_).norm();
            if (length > mp_.max_ray_length_)
            {
                pt_w = (pt_w - md_.ray_pos_) / length * mp_.max_ray_length_ + md_.ray_pos_;
                hit = 0;
            }
        }

        Eigen::Vector3i endpoint;
        PosToIndex(pt_w, endpoint);
        int vox_idx = SetCacheOccupancy(endpoint, hit);

        max_x = std::max(max_x, pt_w(0));
        max_y = std::max(max_y, pt_w(1));
        max_z = std::max(max_z, pt_w(2));

        min_x = std::min(min_x, pt_w(0));
        min_y = std::min(min_y, pt_w(1));
        min_z = std::min(min_z, pt_w(2));

        // raycasting between ray origin and point

        if (vox_idx != INVALID_IDX)
        {
            if (md_.flag_rayend_[vox_idx] == md_.raycast_num_)
            {
                continue;
            }
            else
            {
                md_.flag_rayend_[vox_idx] = md_.raycast_num_;
            }
        }

        raycaster.SetInput(pt_w / mp_.resolution_, md_.ray_pos_ / mp_.resolution_);

        while (raycaster.StepVoxel(ray_voxel))
        {
            vox_idx = SetCacheOccupancy(ray_voxel, 0);

            if (vox_idx != INVALID_IDX)
            {
                if (md_.flag_traverse_[vox_idx] == md_.raycast_num_)
                {
                    break;
                }
                else
                {
                    md_.flag_traverse_[vox_idx] = md_.raycast_num_;
                }
            }
        }
    }

    min_x = std::min(min_x, md_.ray_pos_(0));
    min_y = std::min(min_y, md_.ray_pos_(1));
    min_z = std::min(min_z, md_.ray_pos_(2));

    max_x = std::max(max_x, md_.ray_pos_(0));
    max_y = std::max(max_y, md_.ray_pos_(1));
    max_z = std::max(max_z, md_.ray_pos_(2));
    max_z = std::max(max_z, mp_.ground_height_);

    PosToIndex(Eigen::Vector3d(max_x, max_y, max_z), md_.local_bound_max_);
    PosToIndex(Eigen::Vector3d(min_x, min_y, min_z), md_.local_bound_min_);
    BoundIndex(md_.local_bound_min_);
    BoundIndex(md_.local_bound_max_);

    // update cached occupancy in first-visit order
    Eigen::Vector3d local_range_min = md_.ray_pos_ - mp_.local_update_range_;
    Eigen::Vector3d local_range_max = md_.ray_pos_ + mp_.local_update_range_;

    Eigen::Vector3i min_id, max_id;
    PosToIndex(local_range_min, min_id);
    PosToIndex(local_range_max, max_id);
    BoundIndex(min_id);
    BoundIndex(max_id);

    for (const auto& voxel : md_.cache_voxel_)
    {
        const Eigen::Vector3i& idx = voxel.index;
        const int idx_ctns = voxel.address;
        double log_odds_update =
            md_.count_hit_[idx_ctns] >= md_.count_hit_and_miss_[idx_ctns] - md_.count_hit_[idx_ctns]
            ? mp_.prob_hit_log_
            : mp_.prob_miss_log_;

        md_.count_hit_[idx_ctns] = md_.count_hit_and_miss_[idx_ctns] = 0;

        if (log_odds_update >= 0 && md_.occupancy_buffer_[idx_ctns] >= mp_.clamp_max_log_)
        {
            continue;
        }
        else if (log_odds_update <= 0 && md_.occupancy_buffer_[idx_ctns] <= mp_.clamp_min_log_)
        {
            ApplyOccupancyUpdate(idx, idx_ctns, mp_.clamp_min_log_);
            continue;
        }

        bool in_local = idx(0) >= min_id(0) && idx(0) <= max_id(0) && idx(1) >= min_id(1) &&
            idx(1) <= max_id(1) && idx(2) >= min_id(2) && idx(2) <= max_id(2);
        if (!in_local)
        {
            ApplyOccupancyUpdate(idx, idx_ctns, mp_.clamp_min_log_);
        }

        const double new_log_odds = std::min(
            std::max(md_.occupancy_buffer_[idx_ctns] + log_odds_update, mp_.clamp_min_log_),
            mp_.clamp_max_log_);
        ApplyOccupancyUpdate(idx, idx_ctns, new_log_odds);
    }
    md_.cache_voxel_.clear();
}

Eigen::Vector3d GridMap::GetClosestPointInMap(
    const Eigen::Vector3d& pt, const Eigen::Vector3d& ray_pos)
{
    Eigen::Vector3d diff = pt - ray_pos;
    Eigen::Vector3d max_tc = mp_.map_max_boundary_ - ray_pos;
    Eigen::Vector3d min_tc = mp_.map_min_boundary_ - ray_pos;

    double min_t = 1000000;

    for (int i = 0; i < 3; ++i)
    {
        if (fabs(diff[i]) > 0)
        {
            double t1 = max_tc[i] / diff[i];
            if (t1 > 0 && t1 < min_t)
                min_t = t1;

            double t2 = min_tc[i] / diff[i];
            if (t2 > 0 && t2 < min_t)
                min_t = t2;
        }
    }

    return ray_pos + (min_t - 1e-3) * diff;
}

void GridMap::VisCallback()
{
    {
        std::lock_guard<std::mutex> lock(dds_input_mutex_);
        visualization_pending_ = true;
    }
    visualization_cv_.notify_one();
}

void GridMap::VisualizationWorker()
{
    using Clock = std::chrono::steady_clock;
    constexpr auto kLogInterval = std::chrono::seconds(5);
    auto stats_start = Clock::now();
    uint64_t task_count = 0;
    double lock_wait_total_ms = 0.0;
    double lock_hold_total_ms = 0.0;
    double lock_hold_max_ms = 0.0;
    VisualizationSnapshot snapshot;
    const std::size_t voxel_count = static_cast<std::size_t>(mp_.map_voxel_num_.prod());

    while (true)
    {
        {
            std::unique_lock<std::mutex> lock(dds_input_mutex_);
            visualization_cv_.wait(
                lock, [this] { return visualization_stop_ || visualization_pending_; });
            if (visualization_stop_)
                return;
            visualization_pending_ = false;
        }
        const bool collect_occupancy = map_pub_ && map_pub_->get_subscription_count() > 0;
        const bool collect_inflated = map_inf_pub_ && map_inf_pub_->get_subscription_count() > 0;
        const bool collect_depth = depth_cloud_pub_->get_subscription_count() > 0;
        const bool export_map = map_visualization_writer_ && map_visualization_writer_->HasReader();
        if (map_visualization_writer_ && !export_map && !collect_depth &&
            sliding_map_bbox_pub_->get_subscription_count() == 0)
            continue;
        snapshot.occupancy_log_odds.resize(collect_occupancy ? voxel_count : 0);
        snapshot.inflation_flags.resize(collect_inflated ? voxel_count : 0);
        if (collect_depth && snapshot.projected_points.capacity() == 0)
            snapshot.projected_points.reserve(uav_navigation_shm::kMaxPoints);

        const auto lock_wait_start = Clock::now();
        auto map_lock = LockForPlanning();
        const auto lock_acquired = Clock::now();
        if (export_map)
            map_visualization_writer_->Publish(GetVisualizationGeometry(),
                md_.occupancy_buffer_.data(), md_.occupancy_buffer_inflate_.data(),
                mp_.min_occupancy_log_);
        CaptureVisualizationSnapshot(snapshot, collect_depth);
        const auto lock_released = Clock::now();
        map_lock.unlock();

        BuildVisualizationClouds(snapshot);
        PublishMap(snapshot.occupancy);
        PublishMapInflate(snapshot.inflated);
        PublishSlidingMapBBox(snapshot.map_min, snapshot.map_max);
        PublishDepthCloud(snapshot.depth);
        const auto task_end = Clock::now();
        ++task_count;
        lock_wait_total_ms +=
            std::chrono::duration<double, std::milli>(lock_acquired - lock_wait_start).count();
        const double lock_hold_ms =
            std::chrono::duration<double, std::milli>(lock_released - lock_acquired).count();
        lock_hold_total_ms += lock_hold_ms;
        lock_hold_max_ms = std::max(lock_hold_max_ms, lock_hold_ms);

        if (task_end - stats_start >= kLogInterval)
        {
            RCLCPP_INFO(node_->get_logger(),
                "[VisStats] tasks=%lu avg_lock_wait=%.3f ms avg_lock_hold=%.3f ms "
                "max_lock_hold=%.3f ms",
                static_cast<unsigned long>(task_count), lock_wait_total_ms / task_count,
                lock_hold_total_ms / task_count, lock_hold_max_ms);
            stats_start = task_end;
            task_count = 0;
            lock_wait_total_ms = 0.0;
            lock_hold_total_ms = 0.0;
            lock_hold_max_ms = 0.0;
        }
    }
}

void GridMap::UpdateOccupancyCallback()
{
    if (!md_.occ_need_update_)
        return;

    /* update occupancy */

    if (!md_.use_cloud_update_)
        ProjectDepthImage();
    RaycastProcess();

    md_.occ_need_update_ = false;
    md_.use_cloud_update_ = false;
}

void GridMap::DepthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr& img,
    const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
{
    if (mp_.sensor_type_ != "depth")
        return;

    if (img->width == 0U || img->height == 0U || img->step == 0U)
        return;
    const bool is_float = img->encoding == sensor_msgs::image_encodings::TYPE_32FC1;
    const bool is_uint16 = img->encoding == sensor_msgs::image_encodings::TYPE_16UC1 ||
        img->encoding == sensor_msgs::image_encodings::MONO16;
    if (!is_float && !is_uint16)
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "[GridMap] unsupported depth encoding: %s", img->encoding.c_str());
        return;
    }
    const std::size_t bytes_per_pixel = is_float ? sizeof(float) : sizeof(std::uint16_t);
    if (img->step < img->width * bytes_per_pixel ||
        img->data.size() < static_cast<std::size_t>(img->step) * img->height)
        return;
    md_.depth_image_rows_ = static_cast<int>(img->height);
    md_.depth_image_cols_ = static_cast<int>(img->width);
    md_.depth_image_.resize(static_cast<std::size_t>(img->width) * img->height);
    for (std::uint32_t row = 0U; row < img->height; ++row)
    {
        const std::uint8_t* source = img->data.data() + static_cast<std::size_t>(row) * img->step;
        for (std::uint32_t column = 0U; column < img->width; ++column)
        {
            std::uint16_t value = 0U;
            if (is_float)
            {
                float meters = 0.0F;
                std::memcpy(&meters, source + static_cast<std::size_t>(column) * sizeof(float),
                    sizeof(meters));
                if (std::isfinite(meters) && meters > 0.0F)
                {
                    const double scaled = static_cast<double>(meters) * mp_.k_depth_scaling_factor_;
                    value = static_cast<std::uint16_t>(std::clamp(scaled, 0.0, 65535.0));
                }
            }
            else
            {
                std::memcpy(&value, source + static_cast<std::size_t>(column) * sizeof(value),
                    sizeof(value));
                if (img->is_bigendian != IsHostBigEndian())
                    value = static_cast<std::uint16_t>((value << 8U) | (value >> 8U));
            }
            md_.depth_image_[static_cast<std::size_t>(row) * img->width + column] = value;
        }
    }

    /* get pose */
    const geometry_msgs::msg::Pose& sensor_pose = pose->pose.pose;
    Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
        sensor_pose.orientation.y, sensor_pose.orientation.z);
    if (ray_q.norm() < 1e-6)
        return;
    ray_q.normalize();

    Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
    if (mp_.need_extrinsic_)
    {
        const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
        ray_pos += pose_r * mp_.depth_extrinsic_.block<3, 1>(0, 3);
        ray_q = Eigen::Quaterniond(pose_r * mp_.depth_extrinsic_.block<3, 3>(0, 0));
        ray_q.normalize();
    }

    nav_msgs::msg::Odometry extrinsic_pose = *pose;
    extrinsic_pose.pose.pose.position.x = ray_pos.x();
    extrinsic_pose.pose.pose.position.y = ray_pos.y();
    extrinsic_pose.pose.pose.position.z = ray_pos.z();
    extrinsic_pose.pose.pose.orientation.x = ray_q.x();
    extrinsic_pose.pose.pose.orientation.y = ray_q.y();
    extrinsic_pose.pose.pose.orientation.z = ray_q.z();
    extrinsic_pose.pose.pose.orientation.w = ray_q.w();
    extrinsic_pose.child_frame_id =
        pose->child_frame_id.empty() ? "sensor_extrinsic" : pose->child_frame_id + "_extrinsic";
    extrinsic_pose_pub_->publish(extrinsic_pose);

    std::unique_lock<std::shared_mutex> map_lock(map_mutex_);
    md_.ray_pos_ = ray_pos;
    md_.ray_q_ = ray_q;
    md_.use_cloud_update_ = false;
    UpdateSlidingMap(md_.ray_pos_);
    if (IsInMap(md_.ray_pos_))
    {
        md_.has_ray_pose_ = true;
        md_.update_num_ += 1;
        md_.occ_need_update_ = true;
    }
    else
    {
        md_.occ_need_update_ = false;
    }
}

void GridMap::SensorPoseCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& pose_msg)
{
    if (mp_.sensor_type_ != "lidar")
        return;

    const geometry_msgs::msg::Pose& sensor_pose = pose_msg->pose.pose;
    Eigen::Quaterniond ray_q(sensor_pose.orientation.w, sensor_pose.orientation.x,
        sensor_pose.orientation.y, sensor_pose.orientation.z);
    if (ray_q.norm() < 1e-6)
        return;
    ray_q.normalize();

    Eigen::Vector3d ray_pos(sensor_pose.position.x, sensor_pose.position.y, sensor_pose.position.z);
    if (mp_.need_extrinsic_)
    {
        const Eigen::Matrix3d pose_r = ray_q.toRotationMatrix();
        ray_pos += pose_r * mp_.lidar_extrinsic_.block<3, 1>(0, 3);
        ray_q = Eigen::Quaterniond(pose_r * mp_.lidar_extrinsic_.block<3, 3>(0, 0));
        ray_q.normalize();
    }
    if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
        return;

    md_.ray_pos_ = ray_pos;
    md_.ray_q_ = ray_q;
    md_.has_ray_pose_ = true;
    UpdateSlidingMap(md_.ray_pos_);
}

void GridMap::SlidingMapFrameCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
{
    const geometry_msgs::msg::Point& pos = pose->pose.pose.position;
    md_.sliding_map_frame_pos_ = Eigen::Vector3d(pos.x, pos.y, pos.z);
    if (mp_.sensor_type_ == "lidar" && mp_.sensor_pose_from_body_)
        SensorPoseCallback(pose);
}

void GridMap::SensorWorker()
{
    using Clock = std::chrono::steady_clock;
    constexpr auto kLogInterval = std::chrono::seconds(5);
    auto stats_start = Clock::now();
    uint64_t update_count = 0;
    uint64_t skipped_count = 0;
    double update_total_ms = 0.0;
    double update_min_ms = std::numeric_limits<double>::max();
    double update_max_ms = 0.0;
    double lock_wait_total_ms = 0.0;

    while (true)
    {
        sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
        nav_msgs::msg::Odometry::ConstSharedPtr body_pose;
        nav_msgs::msg::Odometry::ConstSharedPtr sensor_pose;
        if (navigation_shm_reader_)
        {
            uav_navigation_shm::PoseRecord body_record;
            uav_navigation_shm::PoseRecord sensor_record;
            std::vector<uav_navigation_shm::PointXYZ> points;
            const bool have_body =
                navigation_shm_reader_->ReadBody(navigation_shm_body_sequence_, body_record);
            const bool have_cloud = navigation_shm_reader_->ReadCloud(
                navigation_shm_cloud_sequence_, sensor_record, points);
            if (have_body)
                body_pose = MakeSharedMemoryOdometry(body_record, mp_.frame_id_, "base_link");
            if (have_cloud)
            {
                sensor_pose =
                    MakeSharedMemoryOdometry(sensor_record, mp_.frame_id_, "depth_camera_frame");
                cloud = MakeSharedMemoryCloud(points, sensor_record.stamp_ns);
                dds_cloud_received_.fetch_add(1, std::memory_order_relaxed);
            }
            if (!have_body && !have_cloud)
            {
                std::unique_lock<std::mutex> lock(dds_input_mutex_);
                dds_input_cv_.wait_for(
                    lock, std::chrono::milliseconds(5), [this] { return sensor_worker_stop_; });
                if (sensor_worker_stop_)
                    return;
                continue;
            }
        }
        else
        {
            std::unique_lock<std::mutex> lock(dds_input_mutex_);
            dds_input_cv_.wait(lock, [this]
                { return sensor_worker_stop_ || latest_dds_body_pose_ || latest_dds_cloud_; });
            if (sensor_worker_stop_)
                return;
            cloud = std::move(latest_dds_cloud_);
            body_pose = std::move(latest_dds_body_pose_);
        }
        const auto lock_wait_start = Clock::now();
        std::unique_lock<std::shared_mutex> map_lock(map_mutex_);
        const double lock_wait_ms =
            std::chrono::duration<double, std::milli>(Clock::now() - lock_wait_start).count();
        if (body_pose)
        {
            SlidingMapFrameCallback(body_pose);
            if (body_pose_callback_)
                body_pose_callback_(body_pose);
        }
        if (sensor_pose)
            SensorPoseCallback(sensor_pose);
        if (cloud)
        {
            const auto update_start = Clock::now();
            CloudCallback(cloud);
            const bool update_requested = md_.occ_need_update_;
            if (update_requested)
            {
                UpdateOccupancyCallback();
                const double update_ms =
                    std::chrono::duration<double, std::milli>(Clock::now() - update_start).count();
                ++update_count;
                update_total_ms += update_ms;
                update_min_ms = std::min(update_min_ms, update_ms);
                update_max_ms = std::max(update_max_ms, update_ms);
                lock_wait_total_ms += lock_wait_ms;
            }
            else
            {
                ++skipped_count;
            }
        }

        const auto now = Clock::now();
        if (now - stats_start >= kLogInterval)
        {
            const double avg_update_ms = update_count > 0 ? update_total_ms / update_count : 0.0;
            const double min_update_ms = update_count > 0 ? update_min_ms : 0.0;
            const double avg_lock_wait_ms =
                update_count > 0 ? lock_wait_total_ms / update_count : 0.0;
            RCLCPP_INFO(node_->get_logger(),
                "[MapStats] updates=%lu avg=%.3f ms min=%.3f ms max=%.3f ms "
                "avg_lock_wait=%.3f ms skipped=%lu input_received=%lu overwritten=%lu",
                static_cast<unsigned long>(update_count), avg_update_ms, min_update_ms,
                update_max_ms, avg_lock_wait_ms, static_cast<unsigned long>(skipped_count),
                static_cast<unsigned long>(
                    dds_cloud_received_.exchange(0, std::memory_order_relaxed)),
                static_cast<unsigned long>(
                    dds_cloud_overwritten_.exchange(0, std::memory_order_relaxed)));
            stats_start = now;
            update_count = 0;
            skipped_count = 0;
            update_total_ms = 0.0;
            update_min_ms = std::numeric_limits<double>::max();
            update_max_ms = 0.0;
            lock_wait_total_ms = 0.0;
        }
    }
}

void GridMap::CloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& img)
{
    if (mp_.sensor_type_ != "lidar")
        return;

    if (!md_.has_ray_pose_)
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
            "[GridMap] no lidar pose received for cloud update");
        return;
    }

    md_.has_cloud_ = true;
    if (img->width == 0U || img->height == 0U || img->point_step == 0U || img->data.empty())
        return;

    std::array<int, 3> field_offsets{-1, -1, -1};
    for (const auto& field : img->fields)
    {
        int index = -1;
        if (field.name == "x")
            index = 0;
        else if (field.name == "y")
            index = 1;
        else if (field.name == "z")
            index = 2;
        if (index >= 0 && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
            field.count == 1U)
            field_offsets[static_cast<std::size_t>(index)] = static_cast<int>(field.offset);
    }
    if (field_offsets[0] < 0 || field_offsets[1] < 0 || field_offsets[2] < 0)
    {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
            "[GridMap] PointCloud2 requires float32 x/y/z fields");
        return;
    }

    const Eigen::Matrix3d sensor_r = md_.ray_q_.toRotationMatrix();
    const Eigen::Vector3d ray_pos = md_.ray_pos_;
    if (!std::isfinite(ray_pos.x()) || !std::isfinite(ray_pos.y()) || !std::isfinite(ray_pos.z()))
        return;

    UpdateSlidingMap(ray_pos);

    md_.proj_points_cnt = 0;

    for (std::uint32_t row = 0U; row < img->height; ++row)
    {
        const std::size_t row_base = static_cast<std::size_t>(row) * img->row_step;
        for (std::uint32_t column = 0U; column < img->width; ++column)
        {
            const std::size_t point_base =
                row_base + static_cast<std::size_t>(column) * img->point_step;
            float x = 0.0F, y = 0.0F, z = 0.0F;
            if (!ReadFloat32(*img, point_base + static_cast<std::size_t>(field_offsets[0]), x) ||
                !ReadFloat32(*img, point_base + static_cast<std::size_t>(field_offsets[1]), y) ||
                !ReadFloat32(*img, point_base + static_cast<std::size_t>(field_offsets[2]), z) ||
                !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
                continue;

            Eigen::Vector3d pt_world;
            if (mp_.cloud_is_world_)
                pt_world = Eigen::Vector3d(x, y, z);
            else
                pt_world = sensor_r * Eigen::Vector3d(x, y, z) + ray_pos;
            const Eigen::Vector3d devi = pt_world - ray_pos;
            const double ray_length = devi.norm();
            const bool in_local_range = fabs(devi(0)) <= mp_.local_update_range_(0) &&
                fabs(devi(1)) <= mp_.local_update_range_(1) &&
                fabs(devi(2)) <= mp_.local_update_range_(2);
            if (!in_local_range && ray_length <= mp_.max_ray_length_)
                continue;

            if (md_.proj_points_cnt >= static_cast<int>(md_.proj_points_.size()))
                md_.proj_points_.push_back(pt_world);
            else
                md_.proj_points_[md_.proj_points_cnt] = pt_world;

            md_.proj_points_cnt++;
        }
    }

    if (md_.proj_points_cnt == 0)
        return;

    md_.use_cloud_update_ = true;
    md_.occ_need_update_ = true;
    md_.has_first_depth_ = true;
}

plan_env::map_visualization::Geometry GridMap::GetVisualizationGeometry() const
{
    plan_env::map_visualization::Geometry geometry;
    for (int axis = 0; axis < 3; ++axis)
    {
        geometry.size[axis] = mp_.map_voxel_num_[axis];
        geometry.min_index[axis] = mp_.map_bound_min_idx_[axis];
        geometry.ring_min[axis] = mp_.map_ring_min_[axis];
    }
    geometry.resolution = mp_.resolution_;
    geometry.max_visible_z = md_.has_ray_pose_ ? md_.ray_pos_.z() + mp_.vis_height_
                                                : std::numeric_limits<double>::infinity();
    return geometry;
}

void GridMap::CaptureVisualizationSnapshot(VisualizationSnapshot& snapshot, bool collect_depth)
{
    snapshot.map_min = mp_.map_min_boundary_;
    snapshot.map_max = mp_.map_max_boundary_;
    snapshot.min_index = mp_.map_bound_min_idx_;
    snapshot.ring_min = mp_.map_ring_min_;
    snapshot.max_visible_z = md_.has_ray_pose_ ? md_.ray_pos_.z() + mp_.vis_height_
                                                : std::numeric_limits<double>::infinity();

    // Capture map bounds and storage from the same sliding-map generation.
    if (!snapshot.occupancy_log_odds.empty())
        std::copy(md_.occupancy_buffer_.begin(), md_.occupancy_buffer_.end(),
            snapshot.occupancy_log_odds.begin());
    if (!snapshot.inflation_flags.empty())
        std::copy(md_.occupancy_buffer_inflate_.begin(), md_.occupancy_buffer_inflate_.end(),
            snapshot.inflation_flags.begin());
    if (collect_depth)
        snapshot.projected_points.assign(
            md_.proj_points_.begin(), md_.proj_points_.begin() + md_.proj_points_cnt);
    else
        snapshot.projected_points.clear();
}

void GridMap::BuildVisualizationClouds(VisualizationSnapshot& snapshot) const
{
    snapshot.occupancy.clear();
    snapshot.inflated.clear();
    snapshot.depth.clear();

    const bool collect_occupancy = !snapshot.occupancy_log_odds.empty();
    const bool collect_inflated = !snapshot.inflation_flags.empty();
    if (collect_occupancy || collect_inflated)
    {
        // Dimensions, resolution and occupancy threshold are fixed at InitMap().
        const Eigen::Vector3i& size = mp_.map_voxel_num_;
        const auto center = [this](int index) { return (index + 0.5) * mp_.resolution_; };
        int visible_z = 0;
        while (visible_z < size.z() &&
            !(center(snapshot.min_index.z() + visible_z) > snapshot.max_visible_z))
            ++visible_z;

        int ring_x = snapshot.ring_min.x();
        for (int x = 0; x < size.x() && visible_z > 0; ++x)
        {
            const float world_x = center(snapshot.min_index.x() + x);
            int ring_y = snapshot.ring_min.y();
            for (int y = 0; y < size.y(); ++y)
            {
                const float world_y = center(snapshot.min_index.y() + y);
                const int column = (ring_x * size.y() + ring_y) * size.z();
                int ring_z = snapshot.ring_min.z();
                for (int z = 0; z < visible_z; ++z)
                {
                    const int address = column + ring_z;
                    const bool occupied = collect_occupancy &&
                        snapshot.occupancy_log_odds[address] >= mp_.min_occupancy_log_;
                    const bool inflated =
                        collect_inflated && snapshot.inflation_flags[address] != 0;
                    if (occupied || inflated)
                    {
                        const PointXYZ point{world_x, world_y,
                            static_cast<float>(center(snapshot.min_index.z() + z))};
                        if (occupied)
                            snapshot.occupancy.push_back(point);
                        if (inflated)
                            snapshot.inflated.push_back(point);
                    }
                    if (++ring_z == size.z())
                        ring_z = 0;
                }
                if (++ring_y == size.y())
                    ring_y = 0;
            }
            if (++ring_x == size.x())
                ring_x = 0;
        }
    }

    snapshot.depth.reserve(snapshot.projected_points.size());
    for (const auto& point : snapshot.projected_points)
        snapshot.depth.push_back({static_cast<float>(point.x()), static_cast<float>(point.y()),
            static_cast<float>(point.z())});
}

void GridMap::PublishMap(const std::vector<PointXYZ>& cloud)
{
    if (!map_pub_ || map_pub_->get_subscription_count() == 0)
        return;
    std::vector<std::array<float, 3>> points;
    points.reserve(cloud.size());
    for (const auto& point : cloud)
        points.push_back({point.x, point.y, point.z});
    sensor_msgs::msg::PointCloud2 cloud_msg =
        plan_env::MakeXyzCloud(points, mp_.frame_id_, node_->now());
    map_pub_->publish(cloud_msg);
}

void GridMap::PublishMapInflate(const std::vector<PointXYZ>& cloud)
{
    if (!map_inf_pub_ || map_inf_pub_->get_subscription_count() == 0)
        return;
    std::vector<std::array<float, 3>> points;
    points.reserve(cloud.size());
    for (const auto& point : cloud)
        points.push_back({point.x, point.y, point.z});
    sensor_msgs::msg::PointCloud2 cloud_msg =
        plan_env::MakeXyzCloud(points, mp_.frame_id_, node_->now());
    map_inf_pub_->publish(cloud_msg);
}

void GridMap::PublishSlidingMapBBox(const Eigen::Vector3d& min_pt, const Eigen::Vector3d& max_pt)
{
    if (sliding_map_bbox_pub_->get_subscription_count() == 0)
        return;

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = mp_.frame_id_;
    marker.header.stamp = node_->now();
    marker.ns = "sliding_map";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.04;
    marker.color.r = 0.0;
    marker.color.g = 0.8;
    marker.color.b = 1.0;
    marker.color.a = 1.0;

    Eigen::Vector3d corners[8] = {
        {min_pt.x(), min_pt.y(), min_pt.z()},
        {max_pt.x(), min_pt.y(), min_pt.z()},
        {max_pt.x(), max_pt.y(), min_pt.z()},
        {min_pt.x(), max_pt.y(), min_pt.z()},
        {min_pt.x(), min_pt.y(), max_pt.z()},
        {max_pt.x(), min_pt.y(), max_pt.z()},
        {max_pt.x(), max_pt.y(), max_pt.z()},
        {min_pt.x(), max_pt.y(), max_pt.z()},
    };

    auto push_point = [&](const Eigen::Vector3d& p)
    {
        geometry_msgs::msg::Point point;
        point.x = p.x();
        point.y = p.y();
        point.z = p.z();
        marker.points.push_back(point);
    };

    const int edges[12][2] = {
        {0, 1},
        {1, 2},
        {2, 3},
        {3, 0},
        {4, 5},
        {5, 6},
        {6, 7},
        {7, 4},
        {0, 4},
        {1, 5},
        {2, 6},
        {3, 7},
    };

    for (const auto& edge : edges)
    {
        push_point(corners[edge[0]]);
        push_point(corners[edge[1]]);
    }

    sliding_map_bbox_pub_->publish(marker);
}

void GridMap::PublishUnknown()
{
    PointXYZ pt;
    std::vector<PointXYZ> cloud;

    Eigen::Vector3i min_cut = md_.local_bound_min_;
    Eigen::Vector3i max_cut = md_.local_bound_max_;

    BoundIndex(max_cut);
    BoundIndex(min_cut);

    for (int x = min_cut(0); x <= max_cut(0); ++x)
        for (int y = min_cut(1); y <= max_cut(1); ++y)
            for (int z = min_cut(2); z <= max_cut(2); ++z)
            {
                if (md_.occupancy_buffer_[ToAddress(x, y, z)] < mp_.clamp_min_log_ - 1e-3)
                {
                    Eigen::Vector3d pos;
                    IndexToPos(Eigen::Vector3i(x, y, z), pos);
                    if (md_.has_ray_pose_ && pos(2) > md_.ray_pos_(2) + mp_.vis_height_)
                        continue;

                    pt.x = pos(0);
                    pt.y = pos(1);
                    pt.z = pos(2);
                    cloud.push_back(pt);
                }
            }

    std::vector<std::array<float, 3>> points;
    points.reserve(cloud.size());
    for (const auto& point : cloud)
        points.push_back({point.x, point.y, point.z});
    sensor_msgs::msg::PointCloud2 cloud_msg =
        plan_env::MakeXyzCloud(points, mp_.frame_id_, node_->now());
    unknown_pub_->publish(cloud_msg);
}

bool GridMap::IsOdometryValid()
{
    return md_.has_ray_pose_;
}

bool GridMap::HasDepthObservation()
{
    return md_.has_first_depth_;
}

Eigen::Vector3d GridMap::GetOrigin()
{
    return mp_.map_origin_;
}

void GridMap::GetRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size)
{
    ori = mp_.map_origin_, size = mp_.map_size_;
}

// GridMap

void GridMap::PublishDepthCloud(const std::vector<PointXYZ>& cloud)
{
    if (!depth_cloud_pub_ || depth_cloud_pub_->get_subscription_count() == 0)
        return;
    if (cloud.empty())
        return;

    std::vector<std::array<float, 3>> points;
    points.reserve(cloud.size());
    for (const auto& point : cloud)
        points.push_back({point.x, point.y, point.z});
    sensor_msgs::msg::PointCloud2 cloud_msg =
        plan_env::MakeXyzCloud(points, mp_.frame_id_, node_->now());
    depth_cloud_pub_->publish(cloud_msg);
}

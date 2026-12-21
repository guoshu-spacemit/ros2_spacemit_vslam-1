/**
 * @file grid_map.h
 * @brief Build the local occupancy map from synchronized odometry and sensor data.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Removed declarations for two unavailable grid operations.
 * Added support for shared map visualization on 2026-12-09.
 * Includes code from EGO-Planner (GPLv3).
 */
#ifndef GRID_MAP_H
#define GRID_MAP_H

#include <Eigen/Eigen>
#include <Eigen/StdVector>
#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cmath>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <limits>
#include <random>
#include <nav_msgs/msg/odometry.hpp>
#include <mutex>
#include <condition_variable>
#include <shared_mutex>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rmw/qos_profiles.h>
#include <tuple>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/time_synchronizer.h>

#include <plan_env/raycast.h>
#include <plan_env/navigation_shm.h>
#include <plan_env/map_visualization_shm.h>
#include <plan_env/ros2_native_dds.h>

// voxel hashing
template <typename T>
struct MatrixHash
{
    std::size_t operator()(T const& matrix) const
    {
        size_t seed = 0;
        for (size_t i = 0; i < matrix.size(); ++i)
        {
            auto elem = *(matrix.data() + i);
            seed ^= std::hash<typename T::Scalar>()(elem) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        }
        return seed;
    }
};

// constant parameters

struct MappingParameters
{
    /* map properties */
    Eigen::Vector3d map_origin_, map_size_;
    Eigen::Vector3d map_min_boundary_, map_max_boundary_; // map range in pos
    Eigen::Vector3i map_voxel_num_;                       // map range in index
    Eigen::Vector3i map_bound_min_idx_, map_bound_max_idx_;
    Eigen::Vector3i map_origin_idx_;
    Eigen::Vector3i map_ring_min_;
    Eigen::Vector3d local_update_range_;
    double resolution_, resolution_inv_;
    double obstacles_inflation_z_up, obstacles_inflation_z_down;
    double double_cylinder_radius_, double_cylinder_offset_;
    bool map_sliding_en_;
    double map_sliding_thresh_;
    int map_sliding_thresh_vox_;
    std::string frame_id_, sliding_map_frame_id_;

    /* depth camera intrinsics */
    double cx_, cy_, fx_, fy_;

    /* depth image projection filtering */
    double depth_filter_maxdist_, depth_filter_mindist_;
    int depth_filter_margin_;
    double k_depth_scaling_factor_;
    int skip_pixel_;

    /* raycasting */
    double p_hit_, p_miss_, p_min_, p_max_, p_occ_; // occupancy probability
    double prob_hit_log_, prob_miss_log_, clamp_min_log_, clamp_max_log_,
        min_occupancy_log_;                  // logit of occupancy probability
    double min_ray_length_, max_ray_length_; // range of doing raycasting

    /* visualization and computation time display */
    double vis_height_, ground_height_;
    bool show_occ_time_;

    /* mapping sensor input */
    std::string sensor_type_;
    bool cloud_is_world_;
    bool need_extrinsic_;
    bool sensor_pose_from_body_;
    Eigen::Matrix4d lidar_extrinsic_;
    Eigen::Matrix4d depth_extrinsic_;

    /* active mapping */
    double unknown_flag_;
};

// intermediate mapping data for fusion

struct MappingData
{
    // main map data, occupancy of each voxel and Euclidean distance

    std::vector<double> occupancy_buffer_;
    std::vector<char> occupancy_buffer_inflate_;
    std::vector<int> occupancy_buffer_inflate_cnt_;
    std::vector<Eigen::Vector2i> inflate_xy_offsets_;
    int inflate_z_min_;
    int inflate_z_max_;

    // raycast origin and sensor pose data

    Eigen::Vector3d ray_pos_;
    Eigen::Quaterniond ray_q_;
    Eigen::Vector3d sliding_map_frame_pos_;

    // depth image data

    std::vector<std::uint16_t> depth_image_;
    int depth_image_rows_{0};
    int depth_image_cols_{0};
    int image_cnt_;
    // flags of map state

    bool occ_need_update_;
    bool use_cloud_update_;
    bool has_first_depth_;
    bool has_ray_pose_, has_cloud_;

    // depth image projected point cloud

    std::vector<Eigen::Vector3d> proj_points_;
    int proj_points_cnt;

    // flag buffers for speeding up raycasting

    std::vector<short> count_hit_, count_hit_and_miss_;
    std::vector<char> flag_traverse_, flag_rayend_;
    char raycast_num_;

    struct CachedVoxel
    {
        Eigen::Vector3i index;
        int address;
    };

    std::vector<CachedVoxel> cache_voxel_;

    // range of updating grid

    Eigen::Vector3i local_bound_min_, local_bound_max_;

    // computation time

    double fuse_time_, max_fuse_time_;
    int update_num_;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

/// Local occupancy grid. Call InitMap before use and hold LockForPlanning while reading.
class GridMap
{
public:
    GridMap() {}

    ~GridMap();

    enum
    {
        INVALID_IDX = -10000
    };

    /// Clear the entire occupancy grid.
    void ResetBuffer();
    /// Clear the inclusive voxel bounds containing the two world-frame corners in metres.
    void ResetBuffer(Eigen::Vector3d min, Eigen::Vector3d max);

    inline void PosToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id);
    inline void IndexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos);
    inline int ToAddress(const Eigen::Vector3i& id);
    inline int ToAddress(int& x, int& y, int& z);
    inline bool IsInMap(const Eigen::Vector3d& pos);
    inline bool IsInMap(const Eigen::Vector3i& idx);

    inline void SetOccupancy(Eigen::Vector3d pos, double occ = 1);
    inline void SetOccupied(Eigen::Vector3d pos);
    inline int GetOccupancy(Eigen::Vector3d pos);
    inline int GetOccupancy(Eigen::Vector3i id);
    /// Query the footprint at a world position and yaw in radians.
    inline int GetInflateOccupancy(Eigen::Vector3d pos, double yaw);

    inline void BoundIndex(Eigen::Vector3i& id);
    inline bool IsUnknown(const Eigen::Vector3i& id);
    inline bool IsUnknown(const Eigen::Vector3d& pos);
    inline bool IsKnownFree(const Eigen::Vector3i& id);
    inline bool IsKnownOccupied(const Eigen::Vector3i& id);

    /// Configure sensor inputs and start workers. The node must outlive the grid.
    void InitMap(rclcpp::Node* node);
    using ReadLock = std::shared_lock<std::shared_mutex>;

    /// Hold the returned lock across a planning pass to keep the sliding grid stable.
    ReadLock LockForPlanning() const
    {
        return ReadLock(map_mutex_);
    }

    std::shared_ptr<plan_env::NativeDdsContext> GetDdsContext() const
    {
        return dds_context_;
    }

    /// Register the body pose handler before starting the sensor worker.
    void SetBodyPoseCallback(std::function<void(nav_msgs::msg::Odometry::ConstSharedPtr)> callback)
    {
        body_pose_callback_ = std::move(callback);
    }

    // Read only from the body-pose callback on the input worker thread.
    std::uint32_t BodyPoseWriterPid() const
    {
        return navigation_shm_reader_ ? navigation_shm_reader_->BodyWriterPid() : 0U;
    }

    /// Publish unknown voxels in the current update region using the configured map frame.
    void PublishUnknown();

    /// Return whether a first depth image has been received.
    bool HasDepthObservation();
    /// Return whether a ray origin pose is available.
    bool IsOdometryValid();
    /// Write the map origin and axis lengths in metres into the two output vectors.
    void GetRegion(Eigen::Vector3d& origin, Eigen::Vector3d& size);
    /// Return the side length of one grid cell in metres.
    inline double GetResolution();
    /// Return the current map origin in metres.
    Eigen::Vector3d GetOrigin();

    typedef std::shared_ptr<GridMap> Ptr;

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
    struct PointXYZ
    {
        float x{0.0F};
        float y{0.0F};
        float z{0.0F};
    };

    struct VisualizationSnapshot
    {
        std::vector<double> occupancy_log_odds;
        std::vector<char> inflation_flags;
        std::vector<Eigen::Vector3d> projected_points;
        std::vector<PointXYZ> occupancy;
        std::vector<PointXYZ> inflated;
        std::vector<PointXYZ> depth;
        Eigen::Vector3i min_index;
        Eigen::Vector3i ring_min;
        double max_visible_z;
        Eigen::Vector3d map_min{Eigen::Vector3d::Zero()};
        Eigen::Vector3d map_max{Eigen::Vector3d::Zero()};
    };

    MappingParameters mp_;
    MappingData md_;

    // get depth image and sensor pose
    void DepthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr& img,
        const nav_msgs::msg::Odometry::ConstSharedPtr& pose);
    void SensorPoseCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& pose);
    void SlidingMapFrameCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& pose);
    void CloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& img);

    // update occupancy by raycasting
    void UpdateOccupancyCallback();
    void SensorWorker();
    void VisCallback();
    void VisualizationWorker();
    plan_env::map_visualization::Geometry GetVisualizationGeometry() const;
    void CaptureVisualizationSnapshot(VisualizationSnapshot& snapshot, bool collect_depth);
    void BuildVisualizationClouds(VisualizationSnapshot& snapshot) const;
    void PublishMap(const std::vector<PointXYZ>& cloud);
    void PublishMapInflate(const std::vector<PointXYZ>& cloud);
    void PublishDepthCloud(const std::vector<PointXYZ>& cloud);
    void PublishSlidingMapBBox(const Eigen::Vector3d& min_pt, const Eigen::Vector3d& max_pt);

    // main update process
    void ProjectDepthImage();
    void RaycastProcess();

    inline void InflatePoint(const Eigen::Vector3i& pt, int inf_step_xy, int inf_step_z_up,
        int inf_step_z_down, std::vector<Eigen::Vector3i>& pts);
    /// Query the inflated occupancy of a world position in a captured map buffer.
    inline int GetInflateOccupancyFromBuffer(Eigen::Vector3d pos, const std::vector<char>& buffer);
    inline int GetLocalIndex(int id, int dim) const;
    inline int ToAddressLocal(const Eigen::Vector3i& id_l) const;
    inline int ToAddressLocal(int x, int y, int z) const;
    int SetCacheOccupancy(const Eigen::Vector3i& id, int occ);
    void CountCacheOccupancy(const Eigen::Vector3i& id, int address, int occ);
    inline int ToAddressInMap(const Eigen::Vector3i& id) const;
    Eigen::Vector3d GetClosestPointInMap(const Eigen::Vector3d& pt, const Eigen::Vector3d& ray_pos);
    void UpdateSlidingMap(const Eigen::Vector3d& center);
    void UpdateMapBoundaryFromIndex();
    void ResetAllMapData();
    void ResetCellByAddress(int addr);
    void ResetCellByAddressForSliding(int addr, const std::vector<char>& clear_mask);
    void HashIdToGlobalIndex(int addr, Eigen::Vector3i& id_g) const;
    void ApplyOccupancyUpdate(const Eigen::Vector3i& id, double new_log_odds);
    void ApplyOccupancyUpdate(const Eigen::Vector3i& id, int address, double new_log_odds);
    void RebuildInflationOffsets();
    void UpdateInflation(
        const Eigen::Vector3i& id, int delta, const std::vector<char>* ignore_mask = nullptr);

    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::Image,
        nav_msgs::msg::Odometry>
        SyncPolicyImagePose;
    typedef std::shared_ptr<message_filters::Synchronizer<SyncPolicyImagePose>>
        SynchronizerImagePose;

    rclcpp::Node* node_{nullptr};
    std::shared_ptr<message_filters::Subscriber<sensor_msgs::msg::Image>> depth_sub_;
    std::shared_ptr<message_filters::Subscriber<nav_msgs::msg::Odometry>> depth_pose_sub_;
    SynchronizerImagePose sync_image_pose_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr lidar_pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sliding_map_frame_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    std::unique_ptr<plan_env::NativeDdsSubscriber<sensor_msgs::msg::PointCloud2>> cloud_dds_sub_;
    std::unique_ptr<plan_env::NativeDdsSubscriber<nav_msgs::msg::Odometry>> body_pose_dds_sub_;
    std::shared_ptr<plan_env::NativeDdsContext> dds_context_;
    std::unique_ptr<uav_navigation_shm::Reader> navigation_shm_reader_;
    bool use_navigation_shm_{false};
    std::string navigation_shm_name_{uav_navigation_shm::kDefaultName};
    std::uint64_t navigation_shm_body_sequence_{0U};
    std::uint64_t navigation_shm_cloud_sequence_{0U};
    std::mutex dds_input_mutex_;
    std::condition_variable dds_input_cv_;
    bool sensor_worker_stop_{false};
    std::thread sensor_worker_;
    std::thread visualization_worker_;
    std::unique_ptr<plan_env::map_visualization::Writer> map_visualization_writer_;
    std::condition_variable visualization_cv_;
    bool visualization_stop_{false};
    bool visualization_pending_{false};
    mutable std::shared_mutex map_mutex_;
    sensor_msgs::msg::PointCloud2::ConstSharedPtr latest_dds_cloud_;
    nav_msgs::msg::Odometry::ConstSharedPtr latest_dds_body_pose_;
    std::atomic<uint64_t> dds_cloud_received_{0};
    std::atomic<uint64_t> dds_cloud_overwritten_{0};
    std::function<void(nav_msgs::msg::Odometry::ConstSharedPtr)> body_pose_callback_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_inf_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr sliding_map_bbox_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr unknown_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr depth_cloud_pub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr extrinsic_pose_pub_;
    rclcpp::TimerBase::SharedPtr occ_timer_, vis_timer_;

    //
    std::uniform_real_distribution<double> rand_noise_;
    std::normal_distribution<double> rand_noise2_;
    std::default_random_engine eng_;
};

/* ============================== definition of inline function
 * ============================== */

inline int GridMap::ToAddress(const Eigen::Vector3i& id)
{
    return GetLocalIndex(id(0), 0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) +
        GetLocalIndex(id(1), 1) * mp_.map_voxel_num_(2) + GetLocalIndex(id(2), 2);
}

inline int GridMap::ToAddress(int& x, int& y, int& z)
{
    return GetLocalIndex(x, 0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) +
        GetLocalIndex(y, 1) * mp_.map_voxel_num_(2) + GetLocalIndex(z, 2);
}

inline int GridMap::GetLocalIndex(int id, int dim) const
{
    int local_id = id % mp_.map_voxel_num_(dim);
    if (local_id < 0)
        local_id += mp_.map_voxel_num_(dim);
    return local_id;
}

inline int GridMap::ToAddressLocal(const Eigen::Vector3i& id_l) const
{
    return id_l(0) * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) +
        id_l(1) * mp_.map_voxel_num_(2) + id_l(2);
}

// The caller has already checked the global voxel against the current map bounds.
inline int GridMap::ToAddressInMap(const Eigen::Vector3i& id) const
{
    Eigen::Vector3i local;
    for (int dim = 0; dim < 3; ++dim)
    {
        const int offset = id(dim) - mp_.map_bound_min_idx_(dim);
        const int until_wrap = mp_.map_voxel_num_(dim) - mp_.map_ring_min_(dim);
        local(dim) = offset >= until_wrap ? offset - until_wrap : offset + mp_.map_ring_min_(dim);
    }
    return ToAddressLocal(local);
}

inline int GridMap::ToAddressLocal(int x, int y, int z) const
{
    return x * mp_.map_voxel_num_(1) * mp_.map_voxel_num_(2) + y * mp_.map_voxel_num_(2) + z;
}

inline void GridMap::BoundIndex(Eigen::Vector3i& id)
{
    Eigen::Vector3i id1;
    id1(0) = std::max(std::min(id(0), mp_.map_bound_max_idx_(0)), mp_.map_bound_min_idx_(0));
    id1(1) = std::max(std::min(id(1), mp_.map_bound_max_idx_(1)), mp_.map_bound_min_idx_(1));
    id1(2) = std::max(std::min(id(2), mp_.map_bound_max_idx_(2)), mp_.map_bound_min_idx_(2));
    id = id1;
}

inline bool GridMap::IsUnknown(const Eigen::Vector3i& id)
{
    Eigen::Vector3i id1 = id;
    BoundIndex(id1);
    return md_.occupancy_buffer_[ToAddress(id1)] < mp_.clamp_min_log_ - 1e-3;
}

inline bool GridMap::IsUnknown(const Eigen::Vector3d& pos)
{
    Eigen::Vector3i idc;
    PosToIndex(pos, idc);
    return IsUnknown(idc);
}

inline bool GridMap::IsKnownFree(const Eigen::Vector3i& id)
{
    Eigen::Vector3i id1 = id;
    BoundIndex(id1);
    int adr = ToAddress(id1);

    return md_.occupancy_buffer_[adr] >= mp_.clamp_min_log_ &&
        md_.occupancy_buffer_inflate_[adr] == 0;
}

inline bool GridMap::IsKnownOccupied(const Eigen::Vector3i& id)
{
    Eigen::Vector3i id1 = id;
    BoundIndex(id1);
    int adr = ToAddress(id1);

    return md_.occupancy_buffer_inflate_[adr] == 1;
}

inline void GridMap::SetOccupied(Eigen::Vector3d pos)
{
    if (!IsInMap(pos))
        return;

    Eigen::Vector3i id;
    PosToIndex(pos, id);

    ApplyOccupancyUpdate(id, mp_.clamp_max_log_);
}

inline void GridMap::SetOccupancy(Eigen::Vector3d pos, double occ)
{
    if (occ != 1 && occ != 0)
    {
        std::cout << "occ value error!" << std::endl;
        return;
    }

    if (!IsInMap(pos))
        return;

    Eigen::Vector3i id;
    PosToIndex(pos, id);

    ApplyOccupancyUpdate(id, occ > 0.5 ? mp_.clamp_max_log_ : mp_.clamp_min_log_);
}

inline int GridMap::GetOccupancy(Eigen::Vector3d pos)
{
    if (!IsInMap(pos))
        return -1;

    Eigen::Vector3i id;
    PosToIndex(pos, id);

    return md_.occupancy_buffer_[ToAddress(id)] > mp_.min_occupancy_log_ ? 1 : 0;
}

inline int GridMap::GetInflateOccupancy(Eigen::Vector3d pos, double yaw)
{
    Eigen::Vector3d heading(std::cos(yaw), std::sin(yaw), 0.0);
    Eigen::Vector3d front = pos + mp_.double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = pos - mp_.double_cylinder_offset_ * heading;

    int front_occ = GetInflateOccupancyFromBuffer(front, md_.occupancy_buffer_inflate_);
    if (front_occ != 0)
        return front_occ;

    return GetInflateOccupancyFromBuffer(rear, md_.occupancy_buffer_inflate_);
}

inline int GridMap::GetInflateOccupancyFromBuffer(
    Eigen::Vector3d pos, const std::vector<char>& buffer)
{
    if (!IsInMap(pos))
        return -1;

    Eigen::Vector3i id;
    PosToIndex(pos, id);

    return int(buffer[ToAddress(id)]);
}

inline int GridMap::GetOccupancy(Eigen::Vector3i id)
{
    if (!IsInMap(id))
        return -1;

    return md_.occupancy_buffer_[ToAddress(id)] > mp_.min_occupancy_log_ ? 1 : 0;
}

inline bool GridMap::IsInMap(const Eigen::Vector3d& pos)
{
    if (pos(0) < mp_.map_min_boundary_(0) + 1e-4 || pos(1) < mp_.map_min_boundary_(1) + 1e-4 ||
        pos(2) < mp_.map_min_boundary_(2) + 1e-4)
    {
        return false;
    }
    if (pos(0) > mp_.map_max_boundary_(0) - 1e-4 || pos(1) > mp_.map_max_boundary_(1) - 1e-4 ||
        pos(2) > mp_.map_max_boundary_(2) - 1e-4)
    {
        return false;
    }
    return true;
}

inline bool GridMap::IsInMap(const Eigen::Vector3i& idx)
{
    if (idx(0) < mp_.map_bound_min_idx_(0) || idx(1) < mp_.map_bound_min_idx_(1) ||
        idx(2) < mp_.map_bound_min_idx_(2))
    {
        return false;
    }
    if (idx(0) > mp_.map_bound_max_idx_(0) || idx(1) > mp_.map_bound_max_idx_(1) ||
        idx(2) > mp_.map_bound_max_idx_(2))
    {
        return false;
    }
    return true;
}

inline void GridMap::PosToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& id)
{
    for (int i = 0; i < 3; ++i)
        id(i) = floor(pos(i) * mp_.resolution_inv_);
}

inline void GridMap::IndexToPos(const Eigen::Vector3i& id, Eigen::Vector3d& pos)
{
    for (int i = 0; i < 3; ++i)
        pos(i) = (id(i) + 0.5) * mp_.resolution_;
}

inline void GridMap::InflatePoint(const Eigen::Vector3i& pt, int inf_step_xy, int inf_step_z_up,
    int inf_step_z_down, std::vector<Eigen::Vector3i>& pts)
{
    /* ---------- + shape inflate ---------- */

    /* ---------- all inflate ---------- */
    pts.clear();
    for (int x = -inf_step_xy; x <= inf_step_xy; ++x)
        for (int y = -inf_step_xy; y <= inf_step_xy; ++y)
        {
            if (std::sqrt(x * x + y * y) > inf_step_xy)
                continue;

            for (int z = -inf_step_z_down; z <= inf_step_z_up; ++z)
            {
                pts.push_back(Eigen::Vector3i(pt(0) + x, pt(1) + y, pt(2) + z));
            }
        }
}

inline double GridMap::GetResolution()
{
    return mp_.resolution_;
}

#endif // GRID_MAP_H

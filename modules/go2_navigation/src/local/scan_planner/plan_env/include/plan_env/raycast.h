/**
 * @file raycast.h
 * @brief Traverse grid cells along sensor rays for occupancy updates.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Matched the public Signum declaration to the integer voxel step.
 * Added integer voxel stepping on 2026-12-03.
 * Includes code from EGO-Planner (GPLv3).
 */
#ifndef RAYCAST_H
#define RAYCAST_H

#include <Eigen/Eigen>
#include <vector>

/// Return -1, 0 or 1 for a negative, zero or positive voxel offset, respectively.
int Signum(int offset);

/// Wrap a coordinate into [0, modulus) for a positive modulus.
double Mod(double value, double modulus);

/// Return the ray parameter at the next integer boundary for a nonzero axis step.
double GetNextBoundary(double s, double ds);

/// Append voxel indices in [min, max) starting at output_points_cnt and advance the count.
/// The caller must supply a non-null buffer large enough for every traversed voxel.
void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
    const Eigen::Vector3d& max, int& output_points_cnt, Eigen::Vector3d* output);

/// Replace the non-null output vector with voxel indices in [min, max).
/// Throws std::out_of_range if the traversal records more than 1500 voxels.
void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
    const Eigen::Vector3d& max, std::vector<Eigen::Vector3d>* output);

/// Stateful grid traversal. Use one instance per ray and call SetInput before stepping.
class RayCaster
{
private:
    Eigen::Vector3d start_;
    Eigen::Vector3d end_;
    Eigen::Vector3d direction_;
    Eigen::Vector3d min_;
    Eigen::Vector3d max_;
    int x_;
    int y_;
    int z_;
    int end_x_;
    int end_y_;
    int end_z_;
    double max_dist_;
    double dx_;
    double dy_;
    double dz_;
    int step_x_;
    int step_y_;
    int step_z_;
    double t_max_x_;
    double t_max_y_;
    double t_max_z_;
    double t_delta_x_;
    double t_delta_y_;
    double t_delta_z_;
    double dist_;

    int step_num_;

public:
    RayCaster() = default;
    ~RayCaster() = default;

    /// Start a ray in grid coordinates. False means both endpoints share a voxel.
    bool SetInput(const Eigen::Vector3d& start, const Eigen::Vector3d& end);

    /// Write the current voxel as doubles. False marks the final voxel, which is still written.
    bool Step(Eigen::Vector3d& ray_pt);

    /// Write the current voxel and advance. The last voxel is written on false.
    bool StepVoxel(Eigen::Vector3i& voxel)
    {
        voxel = Eigen::Vector3i(x_, y_, z_);
        if (x_ == end_x_ && y_ == end_y_ && z_ == end_z_)
            return false;

        // Keep the original tie-breaking order at voxel edges and corners.
        if (t_max_x_ < t_max_y_)
        {
            if (t_max_x_ < t_max_z_)
            {
                x_ += step_x_;
                t_max_x_ += t_delta_x_;
                return true;
            }
        }
        else if (t_max_y_ < t_max_z_)
        {
            y_ += step_y_;
            t_max_y_ += t_delta_y_;
            return true;
        }
        z_ += step_z_;
        t_max_z_ += t_delta_z_;
        return true;
    }
};

#endif // RAYCAST_H

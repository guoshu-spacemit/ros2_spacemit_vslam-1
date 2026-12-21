/**
 * @file raycast.cpp
 * @brief Traverse grid cells along sensor rays for occupancy updates.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Added attribution for the ray traversal code and comments from Cubes.
 * Portions Copyright © 2011-2012 Kevin Reid (MIT). See LICENSES/cubes_mit.txt
 * in modules/go2_navigation for the full notice.
 * Switched ray traversal to the shared voxel step on 2026-12-03.
 * Includes code from EGO-Planner (GPLv3).
 */
#include <Eigen/Eigen>
#include <cmath>
#include <iostream>
#include <plan_env/raycast.h>

int Signum(int x)
{
    return x == 0 ? 0 : x < 0 ? -1 : 1;
}

double Mod(double value, double modulus)
{
    return fmod(fmod(value, modulus) + modulus, modulus);
}

double GetNextBoundary(double s, double ds)
{
    // Find the smallest positive t such that s+t*ds is an integer.
    if (ds < 0)
    {
        return GetNextBoundary(-s, -ds);
    }
    else
    {
        s = Mod(s, 1);
        // problem is now s+t*ds = 1
        return (1 - s) / ds;
    }
}

void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
    const Eigen::Vector3d& max, int& output_points_cnt, Eigen::Vector3d* output)
{
    // From "A Fast Voxel Traversal Algorithm for Ray Tracing"
    // by John Amanatides and Andrew Woo, 1987
    // <http://www.cse.yorku.ca/~amana/research/grid.pdf>
    // <http://citeseer.ist.psu.edu/viewdoc/summary?doi=10.1.1.42.3443>
    // Extensions to the described algorithm:
    //   • Imposed a distance limit.
    //   • The face passed through to reach the current cube is provided to
    //     the callback.

    // The foundation of this algorithm is a parameterized representation of
    // the provided ray,
    //                    origin + t * direction,
    // except that t is not actually stored; rather, at any given point in the
    // traversal, we keep track of the *greater* t values which we would have
    // if we took a step sufficient to cross a cube boundary along that axis
    // (i.e. change the integer part of the coordinate) in the variables
    // t_max_x, t_max_y, and t_max_z.

    // Cube containing origin point.
    int x = (int)std::floor(start.x());
    int y = (int)std::floor(start.y());
    int z = (int)std::floor(start.z());
    int end_x = (int)std::floor(end.x());
    int end_y = (int)std::floor(end.y());
    int end_z = (int)std::floor(end.z());
    Eigen::Vector3d direction = (end - start);
    double max_dist = direction.squaredNorm();

    // Break out direction vector.
    double dx = end_x - x;
    double dy = end_y - y;
    double dz = end_z - z;

    // Direction to increment x,y,z when stepping.
    int step_x = (int)Signum((int)dx);
    int step_y = (int)Signum((int)dy);
    int step_z = (int)Signum((int)dz);

    // See description above. The initial values depend on the fractional
    // part of the origin.
    double t_max_x = GetNextBoundary(start.x(), dx);
    double t_max_y = GetNextBoundary(start.y(), dy);
    double t_max_z = GetNextBoundary(start.z(), dz);

    // The change in t when taking a step (always positive).
    double t_delta_x = ((double)step_x) / dx;
    double t_delta_y = ((double)step_y) / dy;
    double t_delta_z = ((double)step_z) / dz;

    // Avoids an infinite loop.
    if (step_x == 0 && step_y == 0 && step_z == 0)
        return;

    double dist = 0;
    while (true)
    {
        if (x >= min.x() && x < max.x() && y >= min.y() && y < max.y() && z >= min.z() &&
            z < max.z())
        {
            output[output_points_cnt](0) = x;
            output[output_points_cnt](1) = y;
            output[output_points_cnt](2) = z;

            output_points_cnt++;
            dist = sqrt((x - start(0)) * (x - start(0)) + (y - start(1)) * (y - start(1)) +
                (z - start(2)) * (z - start(2)));

            if (dist > max_dist)
                return;

            /*            if (output_points_cnt > 1500) {
                            std::cerr << "Error, too many racyast voxels." <<
                std::endl;
                            throw std::out_of_range("Too many raycast voxels");
                        }*/
        }

        if (x == end_x && y == end_y && z == end_z)
            break;

        // t_max_x stores the t-value at which we cross a cube boundary along the
        // X axis, and similarly for Y and Z. Therefore, choosing the least tMax
        // chooses the closest cube boundary. Only the first case of the four
        // has been commented in detail.
        if (t_max_x < t_max_y)
        {
            if (t_max_x < t_max_z)
            {
                // Update which cube we are now in.
                x += step_x;
                // Adjust t_max_x to the next X-oriented boundary crossing.
                t_max_x += t_delta_x;
            }
            else
            {
                z += step_z;
                t_max_z += t_delta_z;
            }
        }
        else
        {
            if (t_max_y < t_max_z)
            {
                y += step_y;
                t_max_y += t_delta_y;
            }
            else
            {
                z += step_z;
                t_max_z += t_delta_z;
            }
        }
    }
}

void Raycast(const Eigen::Vector3d& start, const Eigen::Vector3d& end, const Eigen::Vector3d& min,
    const Eigen::Vector3d& max, std::vector<Eigen::Vector3d>* output)
{
    // From "A Fast Voxel Traversal Algorithm for Ray Tracing"
    // by John Amanatides and Andrew Woo, 1987
    // <http://www.cse.yorku.ca/~amana/research/grid.pdf>
    // <http://citeseer.ist.psu.edu/viewdoc/summary?doi=10.1.1.42.3443>
    // Extensions to the described algorithm:
    //   • Imposed a distance limit.
    //   • The face passed through to reach the current cube is provided to
    //     the callback.

    // The foundation of this algorithm is a parameterized representation of
    // the provided ray,
    //                    origin + t * direction,
    // except that t is not actually stored; rather, at any given point in the
    // traversal, we keep track of the *greater* t values which we would have
    // if we took a step sufficient to cross a cube boundary along that axis
    // (i.e. change the integer part of the coordinate) in the variables
    // t_max_x, t_max_y, and t_max_z.

    // Cube containing origin point.
    int x = (int)std::floor(start.x());
    int y = (int)std::floor(start.y());
    int z = (int)std::floor(start.z());
    int end_x = (int)std::floor(end.x());
    int end_y = (int)std::floor(end.y());
    int end_z = (int)std::floor(end.z());
    Eigen::Vector3d direction = (end - start);
    double max_dist = direction.squaredNorm();

    // Break out direction vector.
    double dx = end_x - x;
    double dy = end_y - y;
    double dz = end_z - z;

    // Direction to increment x,y,z when stepping.
    int step_x = (int)Signum((int)dx);
    int step_y = (int)Signum((int)dy);
    int step_z = (int)Signum((int)dz);

    // See description above. The initial values depend on the fractional
    // part of the origin.
    double t_max_x = GetNextBoundary(start.x(), dx);
    double t_max_y = GetNextBoundary(start.y(), dy);
    double t_max_z = GetNextBoundary(start.z(), dz);

    // The change in t when taking a step (always positive).
    double t_delta_x = ((double)step_x) / dx;
    double t_delta_y = ((double)step_y) / dy;
    double t_delta_z = ((double)step_z) / dz;

    output->clear();

    // Avoids an infinite loop.
    if (step_x == 0 && step_y == 0 && step_z == 0)
        return;

    double dist = 0;
    while (true)
    {
        if (x >= min.x() && x < max.x() && y >= min.y() && y < max.y() && z >= min.z() &&
            z < max.z())
        {
            output->push_back(Eigen::Vector3d(x, y, z));

            dist = (Eigen::Vector3d(x, y, z) - start).squaredNorm();

            if (dist > max_dist)
                return;

            if (output->size() > 1500)
            {
                std::cerr << "Error, too many racyast voxels." << std::endl;
                throw std::out_of_range("Too many raycast voxels");
            }
        }

        if (x == end_x && y == end_y && z == end_z)
            break;

        // t_max_x stores the t-value at which we cross a cube boundary along the
        // X axis, and similarly for Y and Z. Therefore, choosing the least tMax
        // chooses the closest cube boundary. Only the first case of the four
        // has been commented in detail.
        if (t_max_x < t_max_y)
        {
            if (t_max_x < t_max_z)
            {
                // Update which cube we are now in.
                x += step_x;
                // Adjust t_max_x to the next X-oriented boundary crossing.
                t_max_x += t_delta_x;
            }
            else
            {
                z += step_z;
                t_max_z += t_delta_z;
            }
        }
        else
        {
            if (t_max_y < t_max_z)
            {
                y += step_y;
                t_max_y += t_delta_y;
            }
            else
            {
                z += step_z;
                t_max_z += t_delta_z;
            }
        }
    }
}

bool RayCaster::SetInput(const Eigen::Vector3d& start, const Eigen::Vector3d& end)
{
    start_ = start;
    end_ = end;

    x_ = (int)std::floor(start_.x());
    y_ = (int)std::floor(start_.y());
    z_ = (int)std::floor(start_.z());
    end_x_ = (int)std::floor(end_.x());
    end_y_ = (int)std::floor(end_.y());
    end_z_ = (int)std::floor(end_.z());
    direction_ = (end_ - start_);
    max_dist_ = direction_.squaredNorm();

    // Break out direction vector.
    dx_ = end_x_ - x_;
    dy_ = end_y_ - y_;
    dz_ = end_z_ - z_;

    // Direction to increment x,y,z when stepping.
    step_x_ = (int)Signum((int)dx_);
    step_y_ = (int)Signum((int)dy_);
    step_z_ = (int)Signum((int)dz_);

    // See description above. The initial values depend on the fractional
    // part of the origin.
    t_max_x_ = GetNextBoundary(start_.x(), dx_);
    t_max_y_ = GetNextBoundary(start_.y(), dy_);
    t_max_z_ = GetNextBoundary(start_.z(), dz_);

    // The change in t when taking a step (always positive).
    t_delta_x_ = ((double)step_x_) / dx_;
    t_delta_y_ = ((double)step_y_) / dy_;
    t_delta_z_ = ((double)step_z_) / dz_;

    dist_ = 0;

    step_num_ = 0;

    // Avoids an infinite loop.
    if (step_x_ == 0 && step_y_ == 0 && step_z_ == 0)
        return false;
    else
        return true;
}

bool RayCaster::Step(Eigen::Vector3d& ray_pt)
{
    Eigen::Vector3i voxel;
    const bool has_next = StepVoxel(voxel);
    ray_pt = voxel.cast<double>();
    return has_next;
}

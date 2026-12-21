/**
 * @file dyn_a_star.cpp
 * @brief Search the local occupancy grid for a collision-free path.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Released the pointer arrays and handled incomplete node pools.
 * Reformatted the A* implementation and added file documentation.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#include "path_searching/dyn_a_star.h"
#include <algorithm>
#include <chrono>
#include <cmath>

AStar::~AStar()
{
    if (!grid_node_map_)
        return;

    for (int i = 0; i < pool_size_(0); i++)
    {
        if (!grid_node_map_[i])
            continue;
        for (int j = 0; j < pool_size_(1); j++)
        {
            if (!grid_node_map_[i][j])
                continue;
            for (int k = 0; k < pool_size_(2); k++)
                delete grid_node_map_[i][j][k];
            delete[] grid_node_map_[i][j];
        }
        delete[] grid_node_map_[i];
    }
    delete[] grid_node_map_;
}

void AStar::InitGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size)
{
    pool_size_ = pool_size;
    center_index_ = pool_size / 2;

    // Null entries let the destructor clean up a partially allocated pool.
    grid_node_map_ = new GridNodePtr**[pool_size_(0)]{};
    for (int i = 0; i < pool_size_(0); i++)
    {
        grid_node_map_[i] = new GridNodePtr*[pool_size_(1)]{};
        for (int j = 0; j < pool_size_(1); j++)
        {
            grid_node_map_[i][j] = new GridNodePtr[pool_size_(2)]{};
            for (int k = 0; k < pool_size_(2); k++)
            {
                grid_node_map_[i][j][k] = new GridNode;
            }
        }
    }

    grid_map_ = occ_map;
}

double AStar::GetDiagonalHeuristic(GridNodePtr node1, GridNodePtr node2)
{
    double dx = std::abs(node1->index(0) - node2->index(0));
    double dy = std::abs(node1->index(1) - node2->index(1));
    double dz = std::abs(node1->index(2) - node2->index(2));

    double h = 0.0;
    int diag = std::min(std::min(dx, dy), dz);
    dx -= diag;
    dy -= diag;
    dz -= diag;

    if (dx == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * std::min(dy, dz) + 1.0 * std::abs(dy - dz);
    }
    if (dy == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * std::min(dx, dz) + 1.0 * std::abs(dx - dz);
    }
    if (dz == 0)
    {
        h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * std::min(dx, dy) + 1.0 * std::abs(dx - dy);
    }
    return h;
}

double AStar::GetManhattanHeuristic(GridNodePtr node1, GridNodePtr node2)
{
    double dx = std::abs(node1->index(0) - node2->index(0));
    double dy = std::abs(node1->index(1) - node2->index(1));
    double dz = std::abs(node1->index(2) - node2->index(2));

    return dx + dy + dz;
}

double AStar::GetEuclideanHeuristic(GridNodePtr node1, GridNodePtr node2)
{
    return (node2->index - node1->index).norm();
}

std::vector<GridNodePtr> AStar::RetrievePath(GridNodePtr current)
{
    std::vector<GridNodePtr> path;
    path.push_back(current);

    while (current->came_from != NULL)
    {
        current = current->came_from;
        path.push_back(current);
    }

    return path;
}

bool AStar::ConvertToIndexAndAdjustStartEndPoints(Eigen::Vector3d start_pt, Eigen::Vector3d end_pt,
    Eigen::Vector3i& start_idx, Eigen::Vector3i& end_idx)
{
    if (!Coord2Index(start_pt, start_idx) || !Coord2Index(end_pt, end_idx))
        return false;

    Eigen::Vector3d start_to_end = end_pt - start_pt;
    if (start_to_end.norm() < 1e-6)
        return false;
    const double path_yaw = std::atan2(start_to_end(1), start_to_end(0));
    start_to_end.normalize();

    int occ = CheckOccupancy(Index2Coord(start_idx), path_yaw);
    if (occ)
    {
        do
        {
            start_pt -= start_to_end * step_size_;
            if (!Coord2Index(start_pt, start_idx))
                return false;

            occ = CheckOccupancy(Index2Coord(start_idx), path_yaw);
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                    "[Astar] Start point outside the map region.");
                return false;
            }
        } while (occ);
    }

    occ = CheckOccupancy(Index2Coord(end_idx), path_yaw);
    if (occ)
    {
        do
        {
            end_pt += start_to_end * step_size_;
            if (!Coord2Index(end_pt, end_idx))
                return false;

            occ = CheckOccupancy(Index2Coord(end_idx), path_yaw);
            if (occ == -1)
            {
                RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                    "[Astar] End point outside the map region.");
                return false;
            }
        } while (occ);
    }

    return true;
}

AStarResult AStar::SearchPath(
    const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt)
{
    const auto time_1 = std::chrono::steady_clock::now();
    ++rounds_;

    step_size_ = step_size;
    inv_step_size_ = 1 / step_size;
    center_ = (start_pt + end_pt) / 2;

    Eigen::Vector3i start_idx, end_idx;
    if (!ConvertToIndexAndAdjustStartEndPoints(start_pt, end_pt, start_idx, end_idx))
    {
        RCLCPP_ERROR(rclcpp::get_logger("path_searching"),
            "Unable to handle the initial or end point, force return!");
        return AStarResult::INIT_ERR;
    }

    const Eigen::Vector3d search_start = Index2Coord(start_idx);
    const Eigen::Vector3d search_end = Index2Coord(end_idx);
    const Eigen::Vector2d search_start_xy = search_start.head<2>();
    const Eigen::Vector2d search_xy_delta = search_end.head<2>() - search_start_xy;
    const double search_xy_len2 = search_xy_delta.squaredNorm();

    auto interpolate_zindex_on_search_plane = [&](const int x_idx, const int y_idx) -> int
    {
        if (search_xy_len2 < 1e-8)
            return start_idx(2);

        Eigen::Vector3i sample_idx(x_idx, y_idx, start_idx(2));
        const Eigen::Vector2d sample_xy = Index2Coord(sample_idx).head<2>();
        double ratio = (sample_xy - search_start_xy).dot(search_xy_delta) / search_xy_len2;
        ratio = std::max(0.0, std::min(1.0, ratio));

        const double z = search_start(2) + ratio * (search_end(2) - search_start(2));
        return static_cast<int>((z - center_(2)) * inv_step_size_ + 0.5) + center_index_(2);
    };

    GridNodePtr start_ptr = grid_node_map_[start_idx(0)][start_idx(1)][start_idx(2)];
    GridNodePtr end_ptr = grid_node_map_[end_idx(0)][end_idx(1)][end_idx(2)];

    std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> empty;
    open_set_.swap(empty);

    GridNodePtr neighbor_ptr = NULL;
    GridNodePtr current = NULL;

    end_ptr->index = end_idx;

    start_ptr->index = start_idx;
    start_ptr->rounds = rounds_;
    start_ptr->g_score = 0;
    start_ptr->f_score = GetHeuristic(start_ptr, end_ptr);
    start_ptr->state = GridNode::OPENSET; // put start node in open set
    start_ptr->came_from = NULL;
    open_set_.push(start_ptr); // put start in open set

    double tentative_g_score;

    int num_iter = 0;
    while (!open_set_.empty())
    {
        num_iter++;
        current = open_set_.top();
        open_set_.pop();

        if (current->index(0) == end_ptr->index(0) && current->index(1) == end_ptr->index(1) &&
            current->index(2) == end_ptr->index(2))
        {
            grid_path_ = RetrievePath(current);
            return AStarResult::SUCCESS;
        }
        current->state = GridNode::CLOSEDSET; // move current node from open set to closed set.

        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
            {
                if (dx == 0 && dy == 0)
                    continue;

                Eigen::Vector3i neighbor_idx;
                neighbor_idx(0) = (current->index)(0) + dx;
                neighbor_idx(1) = (current->index)(1) + dy;
                neighbor_idx(2) =
                    interpolate_zindex_on_search_plane(neighbor_idx(0), neighbor_idx(1));

                if (neighbor_idx(0) < 1 || neighbor_idx(0) >= pool_size_(0) - 1 ||
                    neighbor_idx(1) < 1 || neighbor_idx(1) >= pool_size_(1) - 1 ||
                    neighbor_idx(2) < 1 || neighbor_idx(2) >= pool_size_(2) - 1)
                {
                    continue;
                }

                neighbor_ptr = grid_node_map_[neighbor_idx(0)][neighbor_idx(1)][neighbor_idx(2)];
                neighbor_ptr->index = neighbor_idx;

                bool flag_explored = neighbor_ptr->rounds == rounds_;

                if (flag_explored && neighbor_ptr->state == GridNode::CLOSEDSET)
                {
                    continue; // in closed set.
                }

                neighbor_ptr->rounds = rounds_;

                const double neighbor_yaw =
                    std::atan2(static_cast<double>(dy), static_cast<double>(dx));
                if (CheckOccupancy(Index2Coord(neighbor_ptr->index), neighbor_yaw))
                {
                    continue;
                }

                const int dz = neighbor_idx(2) - current->index(2);
                double static_cost = sqrt(dx * dx + dy * dy + dz * dz);
                tentative_g_score = current->g_score + static_cost;

                if (!flag_explored)
                {
                    // discover a new node
                    neighbor_ptr->state = GridNode::OPENSET;
                    neighbor_ptr->came_from = current;
                    neighbor_ptr->g_score = tentative_g_score;
                    neighbor_ptr->f_score = tentative_g_score + GetHeuristic(neighbor_ptr, end_ptr);
                    open_set_.push(neighbor_ptr); // put neighbor in open set and record it.
                }
                else if (tentative_g_score < neighbor_ptr->g_score)
                { // in open set and need update
                    neighbor_ptr->came_from = current;
                    neighbor_ptr->g_score = tentative_g_score;
                    neighbor_ptr->f_score = tentative_g_score + GetHeuristic(neighbor_ptr, end_ptr);
                }
            }
        const auto time_2 = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(time_2 - time_1).count() > 0.2)
        {
            RCLCPP_WARN(rclcpp::get_logger("path_searching"),
                "Failed in A-star path search: 0.2 second time limit exceeded");
            return AStarResult::SEARCH_ERR;
        }
    }

    const auto time_2 = std::chrono::steady_clock::now();

    const double elapsed = std::chrono::duration<double>(time_2 - time_1).count();
    if (elapsed > 0.1)
        RCLCPP_WARN(rclcpp::get_logger("path_searching"), "A-star path search took %.3fs, iter=%d",
            elapsed, num_iter);

    return AStarResult::SEARCH_ERR;
}

std::vector<Eigen::Vector3d> AStar::GetPath()
{
    std::vector<Eigen::Vector3d> path;

    for (auto ptr : grid_path_)
        path.push_back(Index2Coord(ptr->index));

    std::reverse(path.begin(), path.end());
    return path;
}

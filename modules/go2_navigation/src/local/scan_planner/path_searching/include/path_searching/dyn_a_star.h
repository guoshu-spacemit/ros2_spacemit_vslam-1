/**
 * @file dyn_a_star.h
 * @brief Search the local occupancy grid for a collision-free path.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Initialized the node pool pointer for destruction before setup.
 * Updated header guards and formatting.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#ifndef DYN_A_STAR_H
#define DYN_A_STAR_H

#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Eigen>
#include <plan_env/grid_map.h>
#include <queue>

constexpr double kInitialScore = 0.0;
struct GridNode;
typedef GridNode* GridNodePtr;

/// A search can fail during endpoint validation or while expanding the grid.
enum AStarResult
{
    SUCCESS,
    INIT_ERR,
    SEARCH_ERR
};

struct GridNode
{
    enum NodeState
    {
        OPENSET = 1,
        CLOSEDSET = 2,
        UNDEFINED = 3
    };

    int rounds{0}; // Distinguish every call

    NodeState state{UNDEFINED};

    Eigen::Vector3i index;

    double g_score{kInitialScore}, f_score{kInitialScore};
    GridNodePtr came_from{NULL};
};

class NodeComparator
{
public:
    bool operator()(GridNodePtr node1, GridNodePtr node2)
    {
        return node1->f_score > node2->f_score;
    }
};

/// Local grid search. Initialize the node pool once before the first search.
class AStar
{
private:
    GridMap::Ptr grid_map_;

    inline void CoordinateToGridIndexFast(
        const double x, const double y, const double z, int& id_x, int& id_y, int& id_z);

    double GetDiagonalHeuristic(GridNodePtr node1, GridNodePtr node2);
    double GetManhattanHeuristic(GridNodePtr node1, GridNodePtr node2);
    double GetEuclideanHeuristic(GridNodePtr node1, GridNodePtr node2);
    inline double GetHeuristic(GridNodePtr node1, GridNodePtr node2);

    bool ConvertToIndexAndAdjustStartEndPoints(const Eigen::Vector3d start_pt,
        const Eigen::Vector3d end_pt, Eigen::Vector3i& start_idx, Eigen::Vector3i& end_idx);

    inline Eigen::Vector3d Index2Coord(const Eigen::Vector3i& index) const;
    inline bool Coord2Index(const Eigen::Vector3d& pt, Eigen::Vector3i& idx) const;

    inline int CheckOccupancy(const Eigen::Vector3d& pos, const double yaw)
    {
        return grid_map_->GetInflateOccupancy(pos, yaw);
    }

    std::vector<GridNodePtr> RetrievePath(GridNodePtr current);

    double step_size_, inv_step_size_;
    Eigen::Vector3d center_;
    Eigen::Vector3i center_index_, pool_size_;
    const double tie_breaker_ = 1.0 + 1.0 / 10000;

    std::vector<GridNodePtr> grid_path_;

    GridNodePtr*** grid_node_map_{nullptr};
    std::priority_queue<GridNodePtr, std::vector<GridNodePtr>, NodeComparator> open_set_;

    int rounds_{0};

public:
    typedef std::shared_ptr<AStar> Ptr;

    AStar() = default;
    ~AStar();

    /// Bind a valid occupancy map and allocate one search node per pool cell.
    void InitGridMap(GridMap::Ptr occ_map, const Eigen::Vector3i pool_size);

    /// Search between world-frame endpoints using the given positive step size in metres.
    AStarResult SearchPath(
        const double step_size, Eigen::Vector3d start_pt, Eigen::Vector3d end_pt);

    /// Return world positions in start-to-goal order after a successful search.
    std::vector<Eigen::Vector3d> GetPath();
};

inline double AStar::GetHeuristic(GridNodePtr node1, GridNodePtr node2)
{
    return tie_breaker_ * GetDiagonalHeuristic(node1, node2);
}

inline Eigen::Vector3d AStar::Index2Coord(const Eigen::Vector3i& index) const
{
    return ((index - center_index_).cast<double>() * step_size_) + center_;
};

inline bool AStar::Coord2Index(const Eigen::Vector3d& pt, Eigen::Vector3i& idx) const
{
    idx = ((pt - center_) * inv_step_size_ + Eigen::Vector3d(0.5, 0.5, 0.5)).cast<int>() +
        center_index_;

    if (idx(0) < 0 || idx(0) >= pool_size_(0) || idx(1) < 0 || idx(1) >= pool_size_(1) ||
        idx(2) < 0 || idx(2) >= pool_size_(2))
    {
        RCLCPP_ERROR(rclcpp::get_logger("path_searching"), "Ran out of pool, index=%d %d %d",
            idx(0), idx(1), idx(2));
        return false;
    }

    return true;
};

#endif // DYN_A_STAR_H

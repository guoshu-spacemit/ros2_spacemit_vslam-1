/**
 * @file a_star_search.cc
 * @brief Search multilayer elevation grids using the PCT A* planner.
 */
// SPDX-License-Identifier: GPL-2.0-or-later
// Derived from PCT by Bowen Yang and Jie Cheng. See vendor/pct/NOTICE and NOTICE.
// Local changes to PCT A*:
// 2026-10-20: Reset failed requests, widen height hashes and add optional surface adjacency.
// 2026-11-30: Add reachable surface goal selection.
// 2026-12-01: Make the legacy minimum step cost optional for graded obstacle costs.
// 2026-12-19: Document SDK formatting and the explicit <cassert> include.
// 2026-12-20: Adjusted indentation in the search implementation.
// 2026-12-21: SpacemiT updated the modification record.
#include "a_star/a_star_search.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

using std::cout;
using std::endl;

constexpr double kLegacyStepCostFloor = 5.0;

// 9 neighbors in 2d
static std::vector<Eigen::Vector2i> kNeighbors = std::vector<Eigen::Vector2i>{
    Eigen::Vector2i(-1, -1), Eigen::Vector2i(-1, 0), Eigen::Vector2i(-1, 1), Eigen::Vector2i(0, -1),
    Eigen::Vector2i(0, 1),   Eigen::Vector2i(1, -1), Eigen::Vector2i(1, 0),  Eigen::Vector2i(1, 1),
};

void Astar::Init(double cost_threshold, int num_layers, double resolution, double step_cost_weight,
                const Eigen::MatrixXd& cost_map, const Eigen::MatrixXd& height_map,
                const Eigen::MatrixXd& ele_map, bool use_legacy_step_cost_floor)
{
    auto t0 = std::chrono::high_resolution_clock::now();
    cost_threshold_ = cost_threshold;
    step_cost_weight_ = step_cost_weight;
    use_legacy_step_cost_floor_ = use_legacy_step_cost_floor;

    max_x_ = cost_map.cols();
    max_y_ = cost_map.rows() / num_layers;
    max_layers_ = num_layers;
    xy_size_ = max_x_ * max_y_;
    surface_components_.clear();
    next_surface_component_ = 1;

    int row_offset = 0;
    grid_map_.resize(max_layers_);
    for (int i = 0; i < max_layers_; ++i)
    {
        row_offset = i * max_y_;
        grid_map_[i].resize(max_y_);
        for (int j = 0; j < max_y_; ++j)
        {
            grid_map_[i][j].resize(max_x_);
            for (int k = 0; k < max_x_; ++k)
            {
                double height = height_map(j + row_offset, k);
                double z = static_cast<int>(height / resolution);
                grid_map_[i][j][k] = Node(Eigen::Vector3i(z, j, k), nullptr);
                grid_map_[i][j][k].cost = cost_map(j + row_offset, k);
                grid_map_[i][j][k].height = height;
                grid_map_[i][j][k].ele = ele_map(j + row_offset, k);
                grid_map_[i][j][k].layer = i;
            }
        }
    }
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::high_resolution_clock::now() - t0);

    search_layers_offset_.clear();
    search_layers_offset_.emplace_back(0);
    for (int i = 0; i < search_layer_depth_; ++i)
    {
        search_layers_offset_.emplace_back(-(i + 1));
        search_layers_offset_.emplace_back(i + 1);
    }

    printf("Astar initialized, max_x: %d, max_y: %d, max_layers: %d, time elapsed: "
            "%f ms\n",
            max_x_, max_y_, max_layers_, duration.count() / 1000.0);
}

void Astar::Reset()
{
    for (size_t i = 0; i < grid_map_.size(); ++i)
    {
        for (size_t j = 0; j < grid_map_[i].size(); ++j)
        {
            for (size_t k = 0; k < grid_map_[i][j].size(); ++k)
            {
                grid_map_[i][j][k].Reset();
            }
        }
    }
}

void Astar::SetSurfaceAdjacency(bool enabled, double max_step_height)
{
    if (!std::isfinite(max_step_height) || max_step_height <= 0.0)
    {
        throw std::invalid_argument("max_step_height must be finite and positive");
    }
    surface_adjacency_ = enabled;
    max_step_height_ = max_step_height;
    surface_components_.clear();
    next_surface_component_ = 1;
}

std::int64_t Astar::GetHash(const Eigen::Vector3i& idx) const
{
    return static_cast<std::int64_t>(idx[0]) * 10000000 + idx[1] * max_x_ + idx[2];
}

std::int64_t Astar::GetStateHash(const Node* node) const
{
    if (!surface_adjacency_)
        return GetHash(node->idx);
    // Distinct layer aliases can have different actual heights and reachability
    // even when height/resolution truncates them into the same legacy voxel.
    return (static_cast<std::int64_t>(node->layer) * max_y_ + node->idx[1]) * max_x_ + node->idx[2];
}

bool Astar::IsInside(const Eigen::Vector3i& cell) const
{
    return cell[0] >= 0 && cell[0] < max_layers_ && cell[1] >= 0 && cell[1] < max_x_ &&
            cell[2] >= 0 && cell[2] < max_y_;
}

template <typename Visitor> void Astar::VisitSurfaceNeighbors(const Node& node, Visitor visit)
{
    for (const auto& offset : kNeighbors)
    {
        const int row = node.idx[1] + offset[0];
        const int column = node.idx[2] + offset[1];
        if (row < 0 || row >= max_y_ || column < 0 || column >= max_x_)
        {
            continue;
        }
        for (auto& layer : grid_map_)
        {
            auto& neighbor = layer[row][column];
            if (neighbor.cost <= cost_threshold_ &&
                std::abs(neighbor.height - node.height) <= max_step_height_)
            {
                visit(&neighbor);
            }
        }
    }
}

int Astar::FindReachableSurfaceGoal(const Eigen::Vector3i& start, const Eigen::MatrixXi& candidates)
{
    if (!surface_adjacency_ || !IsInside(start) || candidates.cols() != 3)
    {
        throw std::invalid_argument("invalid PCT surface goal search");
    }
    const auto& start_node = grid_map_[start[0]][start[2]][start[1]];
    if (start_node.cost > cost_threshold_ || candidates.rows() == 0)
    {
        return -1;
    }
    if (surface_components_.empty())
    {
        surface_components_.resize(static_cast<std::size_t>(max_layers_) * xy_size_);
    }
    // Traversable surface edges are symmetric, so each component is labeled only once.
    auto& component = surface_components_[GetStateHash(&start_node)];
    if (component == 0)
    {
        component = next_surface_component_++;
        std::vector<const Node*> pending{&start_node};
        for (std::size_t index = 0; index < pending.size(); ++index)
        {
            VisitSurfaceNeighbors(*pending[index],
                                    [&](const Node* neighbor)
                                    {
                                        auto& label = surface_components_[GetStateHash(neighbor)];
                                        if (label == 0)
                                        {
                                            label = component;
                                            pending.push_back(neighbor);
                                        }
                                    });
        }
    }
    for (Eigen::Index index = 0; index < candidates.rows(); ++index)
    {
        const Eigen::Vector3i candidate = candidates.row(index).transpose();
        if (!IsInside(candidate))
        {
            throw std::invalid_argument("PCT surface goal candidate is outside the map");
        }
        const auto& node = grid_map_[candidate[0]][candidate[2]][candidate[1]];
        if (surface_components_[GetStateHash(&node)] == component)
        {
            return static_cast<int>(index);
        }
    }
    return -1;
}

bool Astar::Search(const Eigen::Vector3i& start, const Eigen::Vector3i& goal)
{
    auto t0 = std::chrono::high_resolution_clock::now();

    // A failed search also changes g/parent values. Clear them on every request.
    Reset();
    search_result_.clear();

    auto start_node = &grid_map_[start[0]][start[2]][start[1]];
    auto goal_node = &grid_map_[goal[0]][goal[2]][goal[1]];
    start_node->g = 0.0;

    if (goal_node->cost > cost_threshold_)
    {
        printf("goal node is not reachable, cost: %f", goal_node->cost);
        return false;
    }
    if (surface_adjacency_ && start_node->cost > cost_threshold_)
    {
        printf("start node is not reachable, cost: %f", start_node->cost);
        return false;
    }

    std::priority_queue<Node*, std::vector<Node*>, NodeCompare> open_set;
    std::unordered_map<std::int64_t, Node*> closed_set;

    open_set.push(start_node);

    printf("start searching\n");

    while (!open_set.empty())
    {
        Node* current_node = open_set.top();
        open_set.pop();

        if (current_node->idx == goal_node->idx &&
            (!surface_adjacency_ || current_node->layer == goal_node->layer))
        {
            while (current_node->parent != nullptr)
            {
                // search_result_.emplace_back(Eigen::Vector3i(
                //     current_node->layer, current_node->idx[1],
                //     current_node->idx[2]));
                search_result_.emplace_back(current_node);
                current_node = current_node->parent;
            }
            std::reverse(search_result_.begin(), search_result_.end());
            if (debug_)
                ConvertClosedSetToMatrix(closed_set);
            auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::high_resolution_clock::now() - t0);
            printf("path found, time elapsed: %f ms\n", duration.count() / 1000.0);
            return true;
        }

        closed_set[GetStateHash(current_node)] = current_node;

        // int layer = current_node->layer;
        // if (current_node->ele > 0.5) {
        //   layer = std::min(layer + 1, max_layers_ - 1);
        // } else if (current_node->ele < -0.5) {
        //   layer = std::max(layer - 1, 0);
        // }
        auto relax_neighbor = [&](Node* neighbor_node)
        {
            auto diff = neighbor_node->idx - current_node->idx;
            double step_cost = step_cost_weight_ * neighbor_node->cost;
            if (use_legacy_step_cost_floor_ && step_cost < kLegacyStepCostFloor)
            {
                step_cost = 0.0;
            }
            double tentative_g =
                current_node->g +
                std::sqrt(diff[0] * diff[0] + diff[1] * diff[1] + diff[2] * diff[2]) + step_cost;

            auto p_neighbor = closed_set.find(GetStateHash(neighbor_node));
            if (p_neighbor != closed_set.end() && tentative_g >= p_neighbor->second->g)
            {
                return;
            }
            if (tentative_g < neighbor_node->g)
            {
                neighbor_node->g = tentative_g;
                neighbor_node->f = tentative_g + GetHeuristic(neighbor_node, goal_node);
                neighbor_node->parent = current_node;
                open_set.push(neighbor_node);
            }
        };
        if (surface_adjacency_)
        {
            VisitSurfaceNeighbors(*current_node, relax_neighbor);
            continue;
        }
        const int layer = DecideLayer(current_node);
        for (const auto& neighbor : kNeighbors)
        {
            const int i = current_node->idx[1] + neighbor[0];
            const int j = current_node->idx[2] + neighbor[1];

            if (i < 0 || i >= max_y_ || j < 0 || j >= max_x_)
            {
                continue;
            }

            auto neighbor_node = &grid_map_[layer][i][j];

            if (neighbor_node->cost > cost_threshold_)
            {
                if (abs(neighbor_node->ele) < 0.5)
                {
                    continue;
                }
                else
                {
                    if (std::abs(neighbor_node->height - current_node->height) > 0.3)
                    {
                        continue;
                    }
                }
            }

            // if ((neighbor_node->cost > cost_threshold_) ||
            //     std::abs(neighbor_node->height - current_node->height) > 0.3) {
            //   continue;
            // }

            relax_neighbor(neighbor_node);
        }
    }

    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::high_resolution_clock::now() - t0);
    printf("path not found\n, time elapsed: %f ms\n", duration.count() / 1000.0);
    if (debug_)
    {
        ConvertClosedSetToMatrix(closed_set);
    }
    return false;
}

int Astar::DecideLayer(const Node* cur_node) const
{
    int layer = cur_node->layer;
    int i = cur_node->idx[1];
    int j = cur_node->idx[2];
    double cur_height = cur_node->height;

    int true_layer = layer;

    for (const auto offset : search_layers_offset_)
    {
        int cur_layer = layer + offset;

        if (cur_layer < 0 || cur_layer >= max_layers_)
        {
            continue;
        }

        const Node& search_node = grid_map_[cur_layer][i][j];

        if (abs(search_node.height - cur_height) > 0.2)
        {
            continue;
        }

        if (search_node.ele > 0.5)
        {
            true_layer = std::min(cur_layer + 1, max_layers_ - 1);
            break;
        }
        else if (search_node.ele < -0.5)
        {
            true_layer = std::max(cur_layer - 1, 0);
            break;
        }
    }

    return true_layer;
}

double Astar::CalculateStepCost(const Node* node1, const Node* node2) const
{
    (void)node1;
    (void)node2;
    return 0.0;
}

double Astar::GetHeuristic(const Node* node1, const Node* node2) const
{
    double cost = 0.0;

    if (h_type_ == kEuclidean)
    {
        // l2 distance
        cost = (node1->idx - node2->idx).norm();
    }
    else if (h_type_ == kDiagonal)
    {
        // octile distance
        Eigen::Vector3i d = node1->idx - node2->idx;
        int dx = abs(d(0)), dy = abs(d(1)), dz = abs(d(2));
        int dmin = std::min(dx, std::min(dy, dz));
        int dmax = std::max(dx, std::max(dy, dz));
        int dmid = dx + dy + dz - dmin - dmax;
        double h = std::sqrt(3) * dmin + std::sqrt(2) * (dmid - dmin) + (dmax - dmid);
        cost = h;
    }
    else if (h_type_ == kManhattan)
    {
        cost = (node1->idx - node2->idx).lpNorm<1>();
    }
    else
    {
        assert(false && "not implemented");
    }

    // cost += std::abs(node1->idx[0] - node2->idx[0]) * 10;
    return cost;
}

std::vector<PathPoint> Astar::GetPathPoints() const
{
    std::vector<PathPoint> path_points;

    auto size = search_result_.size();
    path_points.resize(size);

    if (size == 0)
    {
        printf("path is empty\n, convert to path points failed\n");
        return path_points;
    }

    for (size_t i = 0; i < size; ++i)
    {
        // path_points[i].layer = search_result_[i][0];
        // path_points[i].x = search_result_[i][2];
        // path_points[i].y = search_result_[i][1];
        // if (i > 0) {
        //   path_points[i].heading =
        //       std::atan2(search_result_[i][1] - search_result_[i - 1][1],
        //                  search_result_[i][2] - search_result_[i - 1][2]);
        // }
        path_points[i].layer = search_result_[i]->layer;
        path_points[i].x = search_result_[i]->idx(2);
        path_points[i].y = search_result_[i]->idx(1);
        path_points[i].height = search_result_[i]->height;
        if (i > 0)
        {
            path_points[i].heading =
                std::atan2(search_result_[i]->idx(1) - search_result_[i - 1]->idx(1),
                            search_result_[i]->idx(2) - search_result_[i - 1]->idx(2));
        }
    }

    if (size > 1)
    {
        path_points[0].heading = path_points[1].heading;
    }

    return path_points;
}

Eigen::MatrixXd Astar::GetResultMatrix() const
{
    if (search_result_.empty())
    {
        printf("path is empty\n, convert to matrix failed\n");
        return Eigen::MatrixXd();
    }

    Eigen::MatrixXd path_matrix(search_result_.size(), 3);
    for (size_t i = 0; i < search_result_.size(); ++i)
    {
        path_matrix(i, 0) = search_result_[i]->layer;
        path_matrix(i, 1) = search_result_[i]->idx[1];
        path_matrix(i, 2) = search_result_[i]->idx[2];
    }
    return path_matrix;
}

void Astar::ConvertClosedSetToMatrix(const std::unordered_map<std::int64_t, Node*>& closed_set)
{
    visited_set_ = Eigen::MatrixXi(closed_set.size(), 3);
    int count = 0;
    for (auto i = closed_set.begin(); i != closed_set.end(); ++i)
    {
        visited_set_(count, 0) = i->second->layer;
        visited_set_(count, 1) = i->second->idx[1];
        visited_set_(count, 2) = i->second->idx[2];
        count += 1;
    }
}

std::vector<Eigen::Vector3i> Astar::GetNeighbors(Node* node) const
{
    (void)node;
    return std::vector<Eigen::Vector3i>();
}

Eigen::MatrixXd Astar::GetCostLayer(int layer) const
{
    Eigen::MatrixXd cost_layer(max_y_, max_x_);
    for (int i = 0; i < max_y_; ++i)
    {
        for (int j = 0; j < max_x_; ++j)
        {
            cost_layer(i, j) = grid_map_[layer][i][j].cost;
        }
    }
    return cost_layer;
}
Eigen::MatrixXd Astar::GetEleLayer(int layer) const
{
    Eigen::MatrixXd ele_layer(max_y_, max_x_);
    for (int i = 0; i < max_y_; ++i)
    {
        for (int j = 0; j < max_x_; ++j)
        {
            ele_layer(i, j) = grid_map_[layer][i][j].ele;
        }
    }
    return ele_layer;
}

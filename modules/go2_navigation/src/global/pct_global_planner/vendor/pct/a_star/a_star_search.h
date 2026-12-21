/**
 * @file a_star_search.h
 * @brief Search multilayer elevation grids using the PCT A* planner.
 */
// SPDX-License-Identifier: GPL-2.0-or-later
// Derived from PCT by Bowen Yang and Jie Cheng. See vendor/pct/NOTICE and NOTICE.
// Local changes to PCT A*:
// 2026-10-20: Reset failed requests, widen height hashes and add optional surface adjacency.
// 2026-11-30: Add reachable surface goal selection.
// 2026-12-01: Make the legacy minimum step cost optional for graded obstacle costs.
// 2026-12-19: Document SDK formatting and the include guard in place of #pragma once.
// 2026-12-20: Made the A* constructor explicit and updated the include guard.
// 2026-12-21: SpacemiT updated the modification record.
#ifndef A_STAR_SEARCH_H
#define A_STAR_SEARCH_H

#include <Eigen/Core>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "common/data_types.h"

enum HeuristicType : int
{
    kEuclidean = 0,
    kManhattan = 1,
    kDiagonal = 2
};

class Node
{
public:
    Node() = default;
    Node(Eigen::Vector3i idx, Node* parent) : idx(idx), parent(parent) {}
    ~Node() = default;

    bool operator==(const Node& other) const
    {
        return idx == other.idx;
    }

    void Reset()
    {
        f = 0.0;
        g = 1e9;
        parent = nullptr;
    }

    double f = 1e9;
    double g = 1e9;
    double height = 0.0;
    double ele = 0;
    double cost = 0.0;
    int layer = 0;
    Eigen::Vector3i idx = Eigen::Vector3i(0, 0, 0); // layer, row, col
    Node* parent = nullptr;
};

struct NodeCompare
{
    bool operator()(const Node* a, const Node* b) const
    {
        return a->f > b->f;
    }
};

using MultiLayerGridMap = std::vector<std::vector<std::vector<Node>>>;

class Astar
{
public:
    explicit Astar(const HeuristicType h_type = kDiagonal) : h_type_(h_type)
    {
        switch (h_type)
        {
        case kEuclidean:
            printf("Euclidean heuristic is used\n");
            break;
        case kManhattan:
            printf("Manhattan heuristic is used\n");
            break;
        case kDiagonal:
            printf("Diagonal heuristic is used\n");
            break;
        };
    }
    ~Astar() = default;

    void Init(double cost_threshold, int num_layers, double resolution, double step_cost_weight,
                const Eigen::MatrixXd& cost_map, const Eigen::MatrixXd& height_map,
                const Eigen::MatrixXd& ele_map, bool use_legacy_step_cost_floor = true);

    void Reset();

    // Local optional adjacency over actual ground heights. Legacy gateways stay
    // the default; this does not change map costs or the elevation map.
    void SetSurfaceAdjacency(bool enabled, double max_step_height = 0.3);

    void Debug()
    {
        debug_ = true;
    }

    bool Search(const Eigen::Vector3i& start, const Eigen::Vector3i& goal);

    // Return the first reachable candidate row, or -1, in surface adjacency mode.
    // The start and candidate rows use Search's [layer, column, row] order.
    int FindReachableSurfaceGoal(const Eigen::Vector3i& start, const Eigen::MatrixXi& candidates);

    std::vector<PathPoint> GetPathPoints() const;

    Eigen::MatrixXd GetResultMatrix() const;
    Eigen::MatrixXi GetVisitedSet() const
    {
        return visited_set_;
    }

    Eigen::MatrixXd GetCostLayer(int layer) const;
    Eigen::MatrixXd GetEleLayer(int layer) const;

private:
    double CalculateStepCost(const Node* node1, const Node* node2) const;

    int DecideLayer(const Node* cur_node) const;

    std::int64_t GetHash(const Eigen::Vector3i& idx) const;
    std::int64_t GetStateHash(const Node* node) const;
    bool IsInside(const Eigen::Vector3i& cell) const;

    template <typename Visitor> void VisitSurfaceNeighbors(const Node& node, Visitor visit);

    std::vector<Eigen::Vector3i> GetNeighbors(Node* node) const;

    double GetHeuristic(const Node* node1, const Node* node2) const;

    Eigen::MatrixXd PathToMatrix(const std::vector<Eigen::Vector3i>& path);

    void ToPathPoints(const std::vector<Eigen::Vector3i>& path,
                        std::vector<PathPoint>& path_points);

    void ConvertClosedSetToMatrix(const std::unordered_map<std::int64_t, Node*>& closed_set);

private:
    HeuristicType h_type_ = kDiagonal;

    int max_x_ = 0;
    int max_y_ = 0;
    int max_layers_ = 0;
    int xy_size_ = 0;
    double resolution_ = 0;
    MultiLayerGridMap grid_map_;
    double cost_threshold_ = 35;
    double step_cost_weight_ = 1.0;
    bool use_legacy_step_cost_floor_ = true;
    bool surface_adjacency_ = false;
    double max_step_height_ = 0.3;
    std::vector<std::uint32_t> surface_components_;
    std::uint32_t next_surface_component_ = 1;

    int search_layer_depth_ = 1;
    std::vector<int> search_layers_offset_;

    bool debug_ = false;
    Eigen::MatrixXi visited_set_;

    // std::vector<Eigen::Vector3i> search_result_;
    std::vector<Node*> search_result_;
};

#endif // A_STAR_SEARCH_H

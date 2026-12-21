/**
 * @file test_planner_api.cpp
 * @brief Exercise the grid, search and optimizer through their installed public interfaces.
 * Copyright 2026 SpacemiT (Hangzhou) Technology Co. Ltd.
 * SPDX-License-Identifier: Apache-2.0
 */
#include <bspline_opt/bspline_optimizer.h>
#include <path_searching/dyn_a_star.h>
#include <plan_env/grid_map.h>
#include <plan_env/raycast.h>

#include <Eigen/Core>
#include <iostream>
#include <memory>

int main()
{
    // A mismatched declaration in raycast.h can compile inside plan_env but fail here.
    if (Signum(-3) != -1 || Signum(0) != 0 || Signum(4) != 1)
    {
        std::cerr << "Unexpected voxel step direction\n";
        return 1;
    }

    RayCaster ray;
    Eigen::Vector3d voxel;
    if (!ray.SetInput({1.5, 0.5, 0.5}, {0.5, 0.5, 0.5}) ||
        !ray.Step(voxel) || voxel != Eigen::Vector3d::UnitX() ||
        ray.Step(voxel) || voxel != Eigen::Vector3d::Zero())
    {
        std::cerr << "Incorrect voxel sequence for a negative X step\n";
        return 1;
    }

    // Both early shutdown and normal teardown must release the search pool safely.
    AStar pending_search;
    const auto grid = std::make_shared<GridMap>();
    scan_planner::BsplineOptimizer optimizer;
    optimizer.a_star_ = std::make_shared<AStar>();
    optimizer.a_star_->InitGridMap(grid, Eigen::Vector3i(2, 3, 4));
    optimizer.SetEnvironment(grid);
    optimizer.SetControlPoints(Eigen::MatrixXd::Zero(3, 6));
    optimizer.SetBsplineInterval(0.1);
    return 0;
}

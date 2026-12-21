/**
 * @file grid_map_rvv.h
 * @brief Accelerate occupancy-grid updates on RISC-V vector processors.
 */
#ifndef GRID_MAP_RVV_H
#define GRID_MAP_RVV_H

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>

namespace plan_env_rvv
{
void ClassifyRayEndpoints(const Eigen::Vector3d* points, const Eigen::Vector3d& origin,
    double safe_range_squared, std::uint8_t* inside, std::size_t count);
void UpdateInflationRun(int* counts, char* flags, const char* ignored, int count, int delta);
} // namespace plan_env_rvv

#endif // GRID_MAP_RVV_H

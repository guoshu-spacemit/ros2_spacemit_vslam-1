/**
 * @file grid_map_rvv.cpp
 * @brief Accelerate occupancy-grid updates on RISC-V vector processors.
 */
#include "grid_map_rvv.h"

#include <riscv_vector.h>

namespace plan_env_rvv
{
void ClassifyRayEndpoints(const Eigen::Vector3d* points, const Eigen::Vector3d& origin,
    double safe_range_squared, std::uint8_t* inside, std::size_t count)
{
    static_assert(sizeof(Eigen::Vector3d) == 3 * sizeof(double));
    while (count != 0)
    {
        const std::size_t vl = __riscv_vsetvl_e64m2(count);
        const auto xyz = __riscv_vlseg3e64_v_f64m2x3(points->data(), vl);
        const auto x = __riscv_vfsub_vf_f64m2(__riscv_vget_v_f64m2x3_f64m2(xyz, 0), origin.x(), vl);
        const auto y = __riscv_vfsub_vf_f64m2(__riscv_vget_v_f64m2x3_f64m2(xyz, 1), origin.y(), vl);
        const auto z = __riscv_vfsub_vf_f64m2(__riscv_vget_v_f64m2x3_f64m2(xyz, 2), origin.z(), vl);
        auto squared = __riscv_vfmul_vv_f64m2(x, x, vl);
        squared = __riscv_vfmacc_vv_f64m2(squared, y, y, vl);
        squared = __riscv_vfmacc_vv_f64m2(squared, z, z, vl);
        const auto valid = __riscv_vmflt_vf_f64m2_b32(squared, safe_range_squared, vl);
        const auto zero = __riscv_vmv_v_x_u8mf4(0, vl);
        __riscv_vse8_v_u8mf4(inside, __riscv_vmerge_vxm_u8mf4(zero, 1, valid, vl), vl);
        points += vl;
        inside += vl;
        count -= vl;
    }
}

void UpdateInflationRun(int* counts, char* flags, const char* ignored, int count, int delta)
{
    auto* flag_bytes = reinterpret_cast<std::uint8_t*>(flags);
    auto* ignore_bytes = reinterpret_cast<const std::uint8_t*>(ignored);
    while (count > 0)
    {
        const std::size_t vl = __riscv_vsetvl_e32m2(count);
        auto updated = __riscv_vle32_v_i32m2(counts, vl);
        updated = __riscv_vmax_vx_i32m2(__riscv_vadd_vx_i32m2(updated, delta, vl), 0, vl);
        const auto nonzero = __riscv_vmsne_vx_i32m2_b16(updated, 0, vl);
        const auto zero = __riscv_vmv_v_x_u8mf2(0, vl);
        const auto occupied = __riscv_vmerge_vxm_u8mf2(zero, 1, nonzero, vl);
        if (ignore_bytes)
        {
            const auto skip = __riscv_vle8_v_u8mf2(ignore_bytes, vl);
            const auto write = __riscv_vmseq_vx_u8mf2_b16(skip, 0, vl);
            __riscv_vse32_v_i32m2_m(write, counts, updated, vl);
            __riscv_vse8_v_u8mf2_m(write, flag_bytes, occupied, vl);
            ignore_bytes += vl;
        }
        else
        {
            __riscv_vse32_v_i32m2(counts, updated, vl);
            __riscv_vse8_v_u8mf2(flag_bytes, occupied, vl);
        }
        counts += vl;
        flag_bytes += vl;
        count -= vl;
    }
}
} // namespace plan_env_rvv

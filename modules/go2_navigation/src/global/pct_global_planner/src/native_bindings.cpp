/**
 * @file native_bindings.cpp
 * @brief Expose multilayer A* search and elevation maps to the PCT Python planner.
 */
// SPDX-License-Identifier: GPL-2.0-or-later
// Go2 integration changes:
// 2026-11-30: Expose reachable surface goal selection to Python.
// 2026-12-01: Allow the caller to disable the legacy minimum step cost.
// 2026-12-19: Document the SDK file header and formatting changes.
// 2026-12-20: Renamed the map validation function and aligned its calls.
// 2026-12-21: SpacemiT updated the modification record.
#include <cmath>
#include <stdexcept>
#include <pybind11/eigen.h>
#include <pybind11/pybind11.h>
#include "a_star/a_star_search.h"
#include "map_manager/dense_elevation_map.h"

namespace py = pybind11;

void ValidateMap(int layers, double resolution, const Eigen::MatrixXd& cost,
    const Eigen::MatrixXd& height, const Eigen::MatrixXd& gate)
{
    if (layers <= 0 || !std::isfinite(resolution) || resolution <= 0 || cost.rows() <= 0 ||
        cost.cols() <= 0 || cost.rows() % layers != 0 || cost.rows() != height.rows() ||
        cost.cols() != height.cols() || cost.rows() != gate.rows() || cost.cols() != gate.cols() ||
        !cost.allFinite() || !height.allFinite() || !gate.allFinite())
        throw std::invalid_argument("invalid PCT native map dimensions or values");
}

PYBIND11_MODULE(_native, m)
{
    m.doc() = "PCT original multilayer A* and DenseElevationMap";
    py::class_<Astar>(m, "Astar")
        .def(py::init<>())
        .def(
            "init",
            [](Astar& planner, double threshold, int layers, double resolution, double weight,
                const Eigen::MatrixXd& cost, const Eigen::MatrixXd& height,
                const Eigen::MatrixXd& gate, bool use_legacy_step_cost_floor)
            {
                ValidateMap(layers, resolution, cost, height, gate);
                if (!std::isfinite(threshold) || threshold < 0 || !std::isfinite(weight) ||
                    weight < 0)
                    throw std::invalid_argument("PCT cost threshold/weight must be nonnegative");
                planner.Init(threshold, layers, resolution, weight, cost, height, gate,
                    use_legacy_step_cost_floor);
            },
            py::arg("threshold"), py::arg("layers"), py::arg("resolution"), py::arg("weight"),
            py::arg("cost"), py::arg("height"), py::arg("gate"),
            py::arg("use_legacy_step_cost_floor") = true)
        .def("search", &Astar::Search, py::call_guard<py::gil_scoped_release>())
        .def("find_reachable_surface_goal", &Astar::FindReachableSurfaceGoal,
            py::call_guard<py::gil_scoped_release>())
        .def("set_surface_adjacency", &Astar::SetSurfaceAdjacency, py::arg("enabled"),
            py::arg("max_step_height") = 0.3)
        .def("get_result_matrix", &Astar::GetResultMatrix)
        .def("get_cost_layer", &Astar::GetCostLayer)
        .def("get_ele_layer", &Astar::GetEleLayer);
    py::class_<DenseElevationMap>(m, "DenseElevationMap")
        .def(py::init<>())
        .def("init",
            [](DenseElevationMap& map, double resolution, int layers, const Eigen::MatrixXd& cost,
                const Eigen::MatrixXd& gate, const Eigen::MatrixXd& height,
                const Eigen::MatrixXd& ceiling, const Eigen::MatrixXd& gx,
                const Eigen::MatrixXd& gy)
            {
                ValidateMap(layers, resolution, cost, height, gate);
                if (ceiling.rows() != cost.rows() || ceiling.cols() != cost.cols() ||
                    gx.rows() != cost.rows() || gx.cols() != cost.cols() ||
                    gy.rows() != cost.rows() || gy.cols() != cost.cols() || !ceiling.allFinite() ||
                    !gx.allFinite() || !gy.allFinite())
                    throw std::invalid_argument("invalid PCT elevation channels");
                map.Init(resolution, layers, cost, gate, height, ceiling, gx, gy);
            })
        .def("get_height", &DenseElevationMap::GetHeight)
        .def("update_layer", &DenseElevationMap::UpdateLayer);
}

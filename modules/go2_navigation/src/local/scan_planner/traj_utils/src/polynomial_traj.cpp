/**
 * @file polynomial_traj.cpp
 * @brief Construct and evaluate polynomial reference trajectories.
 *
 * SpacemiT modified this file from the SCAN-Planner ROS 2 port for Go2 navigation.
 * 2026-12-20: Standardized SDK naming and formatting.
 * 2026-12-21: Corrected the modification date.
 * Reformatted the trajectory code and added file documentation.
 * Includes code from EGO-Planner (GPLv3).
 * Attribution and modification notice added on 2026-12-19.
 */
#include <iostream>
#include <traj_utils/polynomial_traj.h>

PolynomialTraj PolynomialTraj::GenerateMinSnapTrajectory(const Eigen::MatrixXd& positions,
    const Eigen::Vector3d& start_vel, const Eigen::Vector3d& end_vel,
    const Eigen::Vector3d& start_acc, const Eigen::Vector3d& end_acc,
    const Eigen::VectorXd& durations)
{
    int seg_num = durations.size();
    Eigen::MatrixXd poly_coeff(seg_num, 3 * 6);
    Eigen::VectorXd coefficients_x(6 * seg_num), coefficients_y(6 * seg_num),
        coefficients_z(6 * seg_num);

    int num_f, num_p; // number of fixed and free variables
    int num_d;        // number of all segments' derivatives

    static const auto factorial = [](int x)
    {
        int fac = 1;
        for (int i = x; i > 0; i--)
            fac = fac * i;
        return fac;
    };

    /* ---------- end point derivative ---------- */
    Eigen::VectorXd derivatives_x = Eigen::VectorXd::Zero(seg_num * 6);
    Eigen::VectorXd derivatives_y = Eigen::VectorXd::Zero(seg_num * 6);
    Eigen::VectorXd derivatives_z = Eigen::VectorXd::Zero(seg_num * 6);

    for (int k = 0; k < seg_num; k++)
    {
        /* position to derivative */
        derivatives_x(k * 6) = positions(0, k);
        derivatives_x(k * 6 + 1) = positions(0, k + 1);
        derivatives_y(k * 6) = positions(1, k);
        derivatives_y(k * 6 + 1) = positions(1, k + 1);
        derivatives_z(k * 6) = positions(2, k);
        derivatives_z(k * 6 + 1) = positions(2, k + 1);

        if (k == 0)
        {
            derivatives_x(k * 6 + 2) = start_vel(0);
            derivatives_y(k * 6 + 2) = start_vel(1);
            derivatives_z(k * 6 + 2) = start_vel(2);

            derivatives_x(k * 6 + 4) = start_acc(0);
            derivatives_y(k * 6 + 4) = start_acc(1);
            derivatives_z(k * 6 + 4) = start_acc(2);
        }
        else if (k == seg_num - 1)
        {
            derivatives_x(k * 6 + 3) = end_vel(0);
            derivatives_y(k * 6 + 3) = end_vel(1);
            derivatives_z(k * 6 + 3) = end_vel(2);

            derivatives_x(k * 6 + 5) = end_acc(0);
            derivatives_y(k * 6 + 5) = end_acc(1);
            derivatives_z(k * 6 + 5) = end_acc(2);
        }
    }

    /* ---------- Mapping Matrix A ---------- */
    Eigen::MatrixXd segment_map;
    Eigen::MatrixXd derivative_map = Eigen::MatrixXd::Zero(seg_num * 6, seg_num * 6);

    for (int k = 0; k < seg_num; k++)
    {
        segment_map = Eigen::MatrixXd::Zero(6, 6);
        for (int i = 0; i < 3; i++)
        {
            segment_map(2 * i, i) = factorial(i);
            for (int j = i; j < 6; j++)
                segment_map(2 * i + 1, j) =
                    factorial(j) / factorial(j - i) * pow(durations(k), j - i);
        }
        derivative_map.block(k * 6, k * 6, 6, 6) = segment_map;
    }

    /* ---------- Produce Selection Matrix C' ---------- */
    Eigen::MatrixXd selection_transpose, selection;

    num_f = 2 * seg_num + 4; // 3 + 3 + (seg_num - 1) * 2 = 2m + 4
    num_p = 2 * seg_num - 2; //(seg_num - 1) * 2 = 2m - 2
    num_d = 6 * seg_num;
    selection_transpose = Eigen::MatrixXd::Zero(num_d, num_f + num_p);
    selection_transpose(0, 0) = 1;
    selection_transpose(2, 1) = 1;
    selection_transpose(4, 2) = 1; // stack the start point
    selection_transpose(1, 3) = 1;
    selection_transpose(3, 2 * seg_num + 4) = 1;
    selection_transpose(5, 2 * seg_num + 5) = 1;

    selection_transpose(6 * (seg_num - 1) + 0, 2 * seg_num + 0) = 1;
    selection_transpose(6 * (seg_num - 1) + 1, 2 * seg_num + 1) = 1; // Stack the end point
    selection_transpose(6 * (seg_num - 1) + 2, 4 * seg_num + 0) = 1;
    selection_transpose(6 * (seg_num - 1) + 3, 2 * seg_num + 2) = 1; // Stack the end point
    selection_transpose(6 * (seg_num - 1) + 4, 4 * seg_num + 1) = 1;
    selection_transpose(6 * (seg_num - 1) + 5, 2 * seg_num + 3) = 1; // Stack the end point

    for (int j = 2; j < seg_num; j++)
    {
        selection_transpose(6 * (j - 1) + 0, 2 + 2 * (j - 1) + 0) = 1;
        selection_transpose(6 * (j - 1) + 1, 2 + 2 * (j - 1) + 1) = 1;
        selection_transpose(6 * (j - 1) + 2, 2 * seg_num + 4 + 2 * (j - 2) + 0) = 1;
        selection_transpose(6 * (j - 1) + 3, 2 * seg_num + 4 + 2 * (j - 1) + 0) = 1;
        selection_transpose(6 * (j - 1) + 4, 2 * seg_num + 4 + 2 * (j - 2) + 1) = 1;
        selection_transpose(6 * (j - 1) + 5, 2 * seg_num + 4 + 2 * (j - 1) + 1) = 1;
    }

    selection = selection_transpose.transpose();

    Eigen::VectorXd ordered_derivatives_x = selection * derivatives_x;
    Eigen::VectorXd ordered_derivatives_y = selection * derivatives_y;
    Eigen::VectorXd ordered_derivatives_z = selection * derivatives_z;

    /* ---------- minimum snap matrix ---------- */
    Eigen::MatrixXd snap_cost = Eigen::MatrixXd::Zero(seg_num * 6, seg_num * 6);

    for (int k = 0; k < seg_num; k++)
    {
        for (int i = 3; i < 6; i++)
        {
            for (int j = 3; j < 6; j++)
            {
                snap_cost(k * 6 + i, k * 6 + j) = i * (i - 1) * (i - 2) * j * (j - 1) * (j - 2) /
                    (i + j - 5) * pow(durations(k), (i + j - 5));
            }
        }
    }

    /* ---------- R matrix ---------- */
    Eigen::MatrixXd cost_matrix = selection * derivative_map.transpose().inverse() * snap_cost *
        derivative_map.inverse() * selection_transpose;

    Eigen::VectorXd fixed_derivatives_x(2 * seg_num + 4), fixed_derivatives_y(2 * seg_num + 4),
        fixed_derivatives_z(2 * seg_num + 4);

    fixed_derivatives_x = ordered_derivatives_x.segment(0, 2 * seg_num + 4);
    fixed_derivatives_y = ordered_derivatives_y.segment(0, 2 * seg_num + 4);
    fixed_derivatives_z = ordered_derivatives_z.segment(0, 2 * seg_num + 4);

    Eigen::MatrixXd fixed_cost(2 * seg_num + 4, 2 * seg_num + 4);
    Eigen::MatrixXd fixed_free_cost(2 * seg_num + 4, 2 * seg_num - 2);
    Eigen::MatrixXd free_fixed_cost(2 * seg_num - 2, 2 * seg_num + 4);
    Eigen::MatrixXd free_cost(2 * seg_num - 2, 2 * seg_num - 2);

    fixed_cost = cost_matrix.block(0, 0, 2 * seg_num + 4, 2 * seg_num + 4);
    fixed_free_cost = cost_matrix.block(0, 2 * seg_num + 4, 2 * seg_num + 4, 2 * seg_num - 2);
    free_fixed_cost = cost_matrix.block(2 * seg_num + 4, 0, 2 * seg_num - 2, 2 * seg_num + 4);
    free_cost =
        cost_matrix.block(2 * seg_num + 4, 2 * seg_num + 4, 2 * seg_num - 2, 2 * seg_num - 2);

    /* ---------- close form solution ---------- */

    Eigen::VectorXd free_derivatives_x(2 * seg_num - 2), free_derivatives_y(2 * seg_num - 2),
        free_derivatives_z(2 * seg_num - 2);
    free_derivatives_x = -(free_cost.inverse() * fixed_free_cost.transpose()) * fixed_derivatives_x;
    free_derivatives_y = -(free_cost.inverse() * fixed_free_cost.transpose()) * fixed_derivatives_y;
    free_derivatives_z = -(free_cost.inverse() * fixed_free_cost.transpose()) * fixed_derivatives_z;

    ordered_derivatives_x.segment(2 * seg_num + 4, 2 * seg_num - 2) = free_derivatives_x;
    ordered_derivatives_y.segment(2 * seg_num + 4, 2 * seg_num - 2) = free_derivatives_y;
    ordered_derivatives_z.segment(2 * seg_num + 4, 2 * seg_num - 2) = free_derivatives_z;

    coefficients_x = (derivative_map.inverse() * selection_transpose) * ordered_derivatives_x;
    coefficients_y = (derivative_map.inverse() * selection_transpose) * ordered_derivatives_y;
    coefficients_z = (derivative_map.inverse() * selection_transpose) * ordered_derivatives_z;

    for (int i = 0; i < seg_num; i++)
    {
        poly_coeff.block(i, 0, 1, 6) = coefficients_x.segment(i * 6, 6).transpose();
        poly_coeff.block(i, 6, 1, 6) = coefficients_y.segment(i * 6, 6).transpose();
        poly_coeff.block(i, 12, 1, 6) = coefficients_z.segment(i * 6, 6).transpose();
    }

    /* ---------- use polynomials ---------- */
    PolynomialTraj poly_traj;
    for (int i = 0; i < poly_coeff.rows(); ++i)
    {
        std::vector<double> cx(6), cy(6), cz(6);
        for (int j = 0; j < 6; ++j)
        {
            cx[j] = poly_coeff(i, j), cy[j] = poly_coeff(i, j + 6), cz[j] = poly_coeff(i, j + 12);
        }
        std::reverse(cx.begin(), cx.end());
        std::reverse(cy.begin(), cy.end());
        std::reverse(cz.begin(), cz.end());
        double ts = durations(i);
        poly_traj.AddSegment(cx, cy, cz, ts);
    }

    return poly_traj;
}

PolynomialTraj PolynomialTraj::GenerateSingleSegmentTrajectory(const Eigen::Vector3d& start_pt,
    const Eigen::Vector3d& start_vel, const Eigen::Vector3d& start_acc,
    const Eigen::Vector3d& end_pt, const Eigen::Vector3d& end_vel, const Eigen::Vector3d& end_acc,
    double t)
{
    Eigen::MatrixXd constraints = Eigen::MatrixXd::Zero(6, 6), constraint_row(1, 6);
    Eigen::VectorXd constraints_x(6), constraints_y(6), constraints_z(6);

    constraints(0, 5) = 1;
    constraints(1, 4) = 1;
    constraints(2, 3) = 2;
    constraint_row << pow(t, 5), pow(t, 4), pow(t, 3), pow(t, 2), t, 1;
    constraints.row(3) = constraint_row;
    constraint_row << 5 * pow(t, 4), 4 * pow(t, 3), 3 * pow(t, 2), 2 * t, 1, 0;
    constraints.row(4) = constraint_row;
    constraint_row << 20 * pow(t, 3), 12 * pow(t, 2), 6 * t, 2, 0, 0;
    constraints.row(5) = constraint_row;

    constraints_x << start_pt(0), start_vel(0), start_acc(0), end_pt(0), end_vel(0), end_acc(0);
    constraints_y << start_pt(1), start_vel(1), start_acc(1), end_pt(1), end_vel(1), end_acc(1);
    constraints_z << start_pt(2), start_vel(2), start_acc(2), end_pt(2), end_vel(2), end_acc(2);

    Eigen::VectorXd solution_x = constraints.colPivHouseholderQr().solve(constraints_x);
    Eigen::VectorXd solution_y = constraints.colPivHouseholderQr().solve(constraints_y);
    Eigen::VectorXd solution_z = constraints.colPivHouseholderQr().solve(constraints_z);

    std::vector<double> cx(6), cy(6), cz(6);
    for (int i = 0; i < 6; i++)
    {
        cx[i] = solution_x(i);
        cy[i] = solution_y(i);
        cz[i] = solution_z(i);
    }

    PolynomialTraj poly_traj;
    poly_traj.AddSegment(cx, cy, cz, t);

    return poly_traj;
}

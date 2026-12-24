#include "nmpc/acados_controller.hpp"

#include <chrono>
#include <cmath>
#include <iostream>

namespace {

nmpc::ControlProblem valid_problem(nmpc::MonotonicTime now) {
    nmpc::ControlProblem problem{};
    problem.state.position_ned_m.north = 1.5;
    problem.state.frame = nmpc::CoordinateFrame::local_ned;
    problem.state.sampled_at = now;
    problem.reference.position_ned_m.north = 1.5;
    problem.reference.frame = nmpc::CoordinateFrame::local_ned;
    problem.reference.sampled_at = now;
    problem.obstacle_data.frame = nmpc::CoordinateFrame::local_ned;
    problem.obstacle_data.sampled_at = now;
    problem.obstacle_data.coverage_valid = true;
    return problem;
}

bool finite_command(const nmpc::ControlCommand& command) {
    return std::isfinite(command.acceleration_ned_mps2.north) &&
           std::isfinite(command.acceleration_ned_mps2.east) &&
           std::isfinite(command.acceleration_ned_mps2.down) &&
           std::isfinite(command.yaw_rate_rad_s);
}

}  // namespace

int main() {
    nmpc::AcadosController controller;
    const auto now = std::chrono::steady_clock::now();
    auto problem = valid_problem(now);

    const auto empty_obstacle_result = controller.solve(problem);
    if (empty_obstacle_result.status != nmpc::SolveStatus::success ||
        !finite_command(empty_obstacle_result.command) ||
        std::abs(empty_obstacle_result.command.acceleration_ned_mps2.north) >
            0.05) {
        std::cerr << "Expected a finite near-zero command for a stationary target\n";
        return 1;
    }

    const auto fresh = std::chrono::steady_clock::now();
    problem.state.sampled_at = fresh;
    problem.reference.sampled_at = fresh;
    problem.obstacle_data.sampled_at = fresh;
    problem.obstacle_data.predictions.push_back({
        .samples = {
            {.time_from_now_s = 0.0,
             .center_ned_m = {.north = 100.0},
             .radius_m = 0.5},
        },
    });
    const auto obstacle_result = controller.solve(problem);
    if (obstacle_result.status != nmpc::SolveStatus::success ||
        !finite_command(obstacle_result.command)) {
        std::cerr << "Expected acados to solve with one static obstacle\n";
        return 1;
    }

    problem.obstacle_data.predictions = {{
        .samples = {
            {.time_from_now_s = 0.0,
             .center_ned_m = {.north = 100.0},
             .radius_m = 0.5},
            {.time_from_now_s = 0.05,
             .center_ned_m = {.north = 100.5},
             .radius_m = 0.5},
            {.time_from_now_s = 4.0,
             .center_ned_m = {.north = 101.0},
             .radius_m = 0.5},
        },
    }};
    const auto moving_result = controller.solve(problem);
    if (moving_result.status != nmpc::SolveStatus::success ||
        !finite_command(moving_result.command)) {
        std::cerr << "Expected acados to solve with a moving obstacle prediction\n";
        return 1;
    }

    problem.obstacle_data.predictions.push_back({
        .samples = {
            {.time_from_now_s = 0.0,
             .center_ned_m = {.east = 100.0},
             .radius_m = 0.5},
        },
    });
    problem.obstacle_data.predictions.push_back({
        .samples = {
            {.time_from_now_s = 0.0,
             .center_ned_m = {.down = 100.0},
             .radius_m = 0.5},
        },
    });
    if (controller.solve(problem).status != nmpc::SolveStatus::invalid_input) {
        std::cerr << "Expected obstacle count above generated capacity to be rejected\n";
        return 1;
    }

    problem.state.sampled_at = std::chrono::steady_clock::now() -
                               std::chrono::seconds{1};
    if (controller.solve(problem).status != nmpc::SolveStatus::invalid_input) {
        std::cerr << "Expected stale state to be rejected before solving\n";
        return 1;
    }

    return 0;
}

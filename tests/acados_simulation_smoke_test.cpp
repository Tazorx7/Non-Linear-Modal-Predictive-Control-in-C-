#include "nmpc/acados_controller.hpp"
#include "nmpc_solver_api.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <vector>

namespace {

constexpr double simulation_step_s = 0.1;
constexpr int simulation_steps = 20;
constexpr int safety_samples_per_step = 11;
constexpr nmpc::Vector3 static_obstacle_center{.north = 0.5, .east = 0.25};
constexpr double obstacle_radius_m = 0.1;

enum class Scenario {
    nominal,
    disturbance,
    static_obstacle,
    crossing_obstacle,
};

nmpc::Vector3 moving_obstacle_center(double time_s) {
    return {.north = 0.5, .east = -1.5 + 0.5 * time_s};
}

void advance(nmpc::VehicleState& state, const nmpc::ControlCommand& command,
             const nmpc::Vector3& disturbance) {
    const auto& acceleration = command.acceleration_ned_mps2;
    const nmpc::Vector3 total_acceleration{
        acceleration.north + disturbance.north,
        acceleration.east + disturbance.east,
        acceleration.down + disturbance.down,
    };
    state.position_ned_m.north +=
        state.velocity_ned_mps.north * simulation_step_s +
        0.5 * total_acceleration.north * simulation_step_s * simulation_step_s;
    state.position_ned_m.east +=
        state.velocity_ned_mps.east * simulation_step_s +
        0.5 * total_acceleration.east * simulation_step_s * simulation_step_s;
    state.position_ned_m.down +=
        state.velocity_ned_mps.down * simulation_step_s +
        0.5 * total_acceleration.down * simulation_step_s * simulation_step_s;

    state.velocity_ned_mps.north +=
        total_acceleration.north * simulation_step_s;
    state.velocity_ned_mps.east += total_acceleration.east * simulation_step_s;
    state.velocity_ned_mps.down += total_acceleration.down * simulation_step_s;
    state.yaw_rad += command.yaw_rate_rad_s * simulation_step_s;
}

double position_error(const nmpc::VehicleState& state,
                      const nmpc::TrajectoryReference& reference) {
    return std::hypot(state.position_ned_m.north - reference.position_ned_m.north,
                      state.position_ned_m.east - reference.position_ned_m.east,
                      state.position_ned_m.down - reference.position_ned_m.down);
}

}  // namespace

bool run_scenario(Scenario scenario) {
    nmpc::AcadosController controller;
    nmpc::VehicleState state{};
    state.frame = nmpc::CoordinateFrame::local_ned;
    state.sampled_at = std::chrono::steady_clock::now();

    nmpc::TrajectoryReference reference{};
    reference.position_ned_m.north = 1.0;
    reference.frame = nmpc::CoordinateFrame::local_ned;

    std::vector<nmpc::ObstaclePrediction> obstacles;
    if (scenario == Scenario::static_obstacle) {
        obstacles.push_back({
            .samples = {{
                .time_from_now_s = 0.0,
                .center_ned_m = static_obstacle_center,
                .radius_m = obstacle_radius_m,
            }},
        });
    }

    const double initial_error = position_error(state, reference);
    double minimum_sampled_clearance_m =
        std::numeric_limits<double>::infinity();
    for (int step = 0; step < simulation_steps; ++step) {
        const auto now = std::chrono::steady_clock::now();
        state.sampled_at = now;
        reference.sampled_at = now;
        const double simulation_time_s = step * simulation_step_s;
        if (scenario == Scenario::crossing_obstacle) {
            obstacles = {{
                .samples = {
                    {.time_from_now_s = 0.0,
                     .center_ned_m =
                         moving_obstacle_center(simulation_time_s),
                     .radius_m = obstacle_radius_m},
                    {.time_from_now_s = nmpc_codegen::horizon_seconds,
                     .center_ned_m =
                         moving_obstacle_center(
                             simulation_time_s +
                             nmpc_codegen::horizon_seconds),
                     .radius_m = obstacle_radius_m},
                },
            }};
        }

        nmpc::ControlProblem problem{
            .state = state,
            .reference = reference,
            .obstacle_data = {
                .sampled_at = now,
                .frame = nmpc::CoordinateFrame::local_ned,
                .coverage_valid = true,
                .predictions = obstacles,
            },
        };
        const auto result = controller.solve(problem);
        const auto& acceleration = result.command.acceleration_ned_mps2;
        if (result.status != nmpc::SolveStatus::success) {
            std::cerr << "Controller solve failed at simulation step " << step
                      << " with status " << static_cast<int>(result.status)
                      << '\n';
            return false;
        }
        if (!std::isfinite(acceleration.north) ||
            !std::isfinite(acceleration.east) ||
            !std::isfinite(acceleration.down) ||
            !std::isfinite(result.command.yaw_rate_rad_s) ||
            std::hypot(acceleration.north, acceleration.east,
                       acceleration.down) > nmpc::max_acceleration_mps2 + 1e-5 ||
            std::abs(result.command.yaw_rate_rad_s) >
                nmpc::max_yaw_rate_rad_s + 1e-5) {
            std::cerr << "Controller violated bounds at simulation step "
                  << step << '\n';
            return false;
        }

        if (scenario == Scenario::static_obstacle ||
            scenario == Scenario::crossing_obstacle) {
            for (int sample = 0; sample <= safety_samples_per_step; ++sample) {
                const double elapsed_s =
                    simulation_step_s * sample / safety_samples_per_step;
                const auto& acceleration = result.command.acceleration_ned_mps2;
                const double north =
                    state.position_ned_m.north +
                    state.velocity_ned_mps.north * elapsed_s +
                    0.5 * acceleration.north * elapsed_s * elapsed_s;
                const double east =
                    state.position_ned_m.east +
                    state.velocity_ned_mps.east * elapsed_s +
                    0.5 * acceleration.east * elapsed_s * elapsed_s;
                const double down =
                    state.position_ned_m.down +
                    state.velocity_ned_mps.down * elapsed_s +
                    0.5 * acceleration.down * elapsed_s * elapsed_s;
                const double global_time_s = simulation_time_s + elapsed_s;
                const auto obstacle_center =
                    scenario == Scenario::static_obstacle
                        ? static_obstacle_center
                        : moving_obstacle_center(global_time_s);
                const double clearance = std::hypot(
                                             north - obstacle_center.north,
                                             east - obstacle_center.east,
                                             down - obstacle_center.down) -
                                         obstacle_radius_m;
                minimum_sampled_clearance_m =
                    std::min(minimum_sampled_clearance_m, clearance);
            }
            if (minimum_sampled_clearance_m + 1e-3 <
                nmpc::obstacle_safety_margin_m) {
                std::cerr << "Simulated plant violated the sampled obstacle margin\n";
                return false;
            }
        }

        const nmpc::Vector3 disturbance =
            scenario == Scenario::disturbance
                ? nmpc::Vector3{.east = 0.1}
                : nmpc::Vector3{};
        advance(state, result.command, disturbance);
    }

    const double final_error = position_error(state, reference);
    if (final_error >= initial_error) {
        std::cerr << "Closed-loop smoke simulation did not reduce position error\n";
        return false;
    }
    const char* scenario_name =
        scenario == Scenario::nominal
            ? "Nominal"
            : (scenario == Scenario::disturbance
                   ? "Disturbance"
                   : (scenario == Scenario::static_obstacle
                          ? "Static-obstacle"
                          : "Crossing-obstacle"));
    std::cout << scenario_name
              << " simulation: initial error " << initial_error
              << " m, final error " << final_error << " m\n";
    if (scenario == Scenario::static_obstacle ||
        scenario == Scenario::crossing_obstacle) {
        std::cout << "Obstacle minimum sampled clearance: "
                  << minimum_sampled_clearance_m << " m\n";
    }
    return true;
}

int main() {
    if (!run_scenario(Scenario::nominal)) {
        return 1;
    }
    if (!run_scenario(Scenario::disturbance)) {
        return 1;
    }
    if (!run_scenario(Scenario::static_obstacle)) {
        return 1;
    }
    if (!run_scenario(Scenario::crossing_obstacle)) {
        return 1;
    }
    return 0;
}

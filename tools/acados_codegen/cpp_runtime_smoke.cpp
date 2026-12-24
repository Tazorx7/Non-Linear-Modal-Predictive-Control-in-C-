#include "nmpc_solver_api.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <numbers>

namespace {

constexpr double obstacle_radius_m = 0.8;
constexpr double safety_margin_m = 0.2;
constexpr double max_acceleration_mps2 = 2.5;
constexpr double max_yaw_rate_rad_s = 1.0;
constexpr double initial_path_height_m = 1.4;
constexpr int clearance_samples_per_interval = 10;
constexpr double horizon_seconds = nmpc_codegen::horizon_seconds;
constexpr double reference_path_height_m =
    nmpc_codegen::reference_path_height_m;

using Parameters = std::array<double, nmpc_codegen::parameter_count>;

std::array<double, 7> state_for_stage(double tau, double path_height_m) {
    const double x = -2.0 + 4.0 * (3.0 * tau * tau - 2.0 * tau * tau * tau);
    const double y =
        path_height_m *
        std::pow(std::sin(std::numbers::pi * tau), 2);
    const double vx = 24.0 * tau * (1.0 - tau) / horizon_seconds;
    const double vy =
        path_height_m * std::numbers::pi *
        std::sin(2.0 * std::numbers::pi * tau) / horizon_seconds;
    return {x, y, 0.0, vx, vy, 0.0, 0.0};
}

std::array<double, 7> reference_for_stage(double tau) {
    return state_for_stage(tau, reference_path_height_m);
}

std::array<double, 7> initial_state_guess(double tau) {
    return state_for_stage(tau, initial_path_height_m);
}

Parameters parameters_for_stage(double tau, double next_tau) {
    Parameters parameters{};
    const auto reference = reference_for_stage(tau);
    std::copy(reference.begin(), reference.end(), parameters.begin());
    for (int obstacle = 0; obstacle < nmpc_codegen::obstacle_count; ++obstacle) {
        const int offset = 7 + 8 * obstacle;
        const auto center_for_tau = [obstacle](double value) {
            return obstacle == 0 ? std::array<double, 3>{-0.5 + value, 0.0, 0.0}
                                 : std::array<double, 3>{0.0, 5.0, 0.0};
        };
        const auto center = center_for_tau(tau);
        const auto next_center = center_for_tau(next_tau);
        for (int axis = 0; axis < 3; ++axis) {
            parameters[offset + axis] = center[axis];
            parameters[offset + 4 + axis] = next_center[axis];
        }
        parameters[offset + 3] = obstacle_radius_m + safety_margin_m;
        parameters[offset + 7] = 1.0;
    }
    return parameters;
}

double clearance(const std::array<double, 3>& position,
                 const Parameters& parameters, int obstacle) {
    const int offset = 7 + 8 * obstacle;
    const double north = position[0] - parameters[offset];
    const double east = position[1] - parameters[offset + 1];
    const double down = position[2] - parameters[offset + 2];
    return std::sqrt(north * north + east * east + down * down) -
           (parameters[offset + 3] - safety_margin_m);
}

}  // namespace

int main() {
    auto* solver = nmpc_codegen::create_capsule();
    if (solver == nullptr) {
        std::cerr << "Failed to allocate acados solver capsule\n";
        return 1;
    }

    if (nmpc_codegen::create(solver) != 0) {
        nmpc_codegen::free_capsule(solver);
        std::cerr << "Failed to create acados solver\n";
        return 1;
    }

    std::array<Parameters, nmpc_codegen::horizon_steps + 1> parameters_by_stage{};
    for (int stage = 0; stage <= nmpc_codegen::horizon_steps; ++stage) {
        const double tau =
            static_cast<double>(stage) / nmpc_codegen::horizon_steps;
        const double next_tau = std::min(
            1.0, tau + 1.0 / nmpc_codegen::horizon_steps);
        parameters_by_stage[stage] = parameters_for_stage(tau, next_tau);
        if (nmpc_codegen::update_params(
                solver, stage, parameters_by_stage[stage].data()) != 0) {
            nmpc_codegen::free_solver(solver);
            nmpc_codegen::free_capsule(solver);
            std::cerr << "Failed to set acados parameters\n";
            return 1;
        }
    }

    for (int stage = 0; stage <= nmpc_codegen::horizon_steps; ++stage) {
        const double tau =
            static_cast<double>(stage) / nmpc_codegen::horizon_steps;
        auto state_guess = initial_state_guess(tau);
        nmpc_codegen::set(solver, stage, "x", state_guess.data());

        if (stage < nmpc_codegen::horizon_steps) {
            const double ax =
                24.0 * (1.0 - 2.0 * tau) / (horizon_seconds * horizon_seconds);
            const double ay =
                2.0 * initial_path_height_m * std::numbers::pi *
                std::numbers::pi *
                std::cos(2.0 * std::numbers::pi * tau) /
                (horizon_seconds * horizon_seconds);
            std::array<double, 4> control_guess{ax, ay, 0.0, 0.0};
            nmpc_codegen::set(solver, stage, "u", control_guess.data());
        }
    }

    const auto solve_start = std::chrono::steady_clock::now();
    const int solve_status = nmpc_codegen::solve(solver);
    const auto solve_end = std::chrono::steady_clock::now();
    const double solve_time_ms =
        std::chrono::duration<double, std::milli>(solve_end - solve_start)
            .count();
    std::array<std::array<double, 7>, nmpc_codegen::horizon_steps + 1> states{};
    std::array<std::array<double, 4>, nmpc_codegen::horizon_steps> controls{};
    for (int stage = 0; stage <= nmpc_codegen::horizon_steps; ++stage) {
        nmpc_codegen::get(solver, stage, "x", states[stage].data());
        if (stage < nmpc_codegen::horizon_steps) {
            nmpc_codegen::get(solver, stage, "u", controls[stage].data());
        }
    }

    bool valid = solve_status == 0;
    double minimum_clearance = std::numeric_limits<double>::infinity();
    double maximum_acceleration = 0.0;
    for (int stage = 0; stage <= nmpc_codegen::horizon_steps; ++stage) {
        const auto& state = states[stage];
        const std::array<double, 3> position{state[0], state[1], state[2]};
        for (int obstacle = 0; obstacle < nmpc_codegen::obstacle_count;
             ++obstacle) {
            minimum_clearance = std::min(
                minimum_clearance,
                clearance(position, parameters_by_stage[stage], obstacle));
        }
        for (const double value : state) {
            valid = valid && std::isfinite(value);
        }
    }

    const double timestep =
        horizon_seconds / nmpc_codegen::horizon_steps;
    for (int stage = 0; stage < nmpc_codegen::horizon_steps; ++stage) {
        const auto& state = states[stage];
        const auto& control = controls[stage];
        const double acceleration = std::sqrt(
            control[0] * control[0] + control[1] * control[1] +
            control[2] * control[2]);
        maximum_acceleration = std::max(maximum_acceleration, acceleration);
        for (const double value : control) {
            valid = valid && std::isfinite(value);
        }
        valid = valid &&
                std::abs(control[3]) <= max_yaw_rate_rad_s + 1e-8;

        for (int sample = 1; sample <= clearance_samples_per_interval; ++sample) {
            const double fraction =
                static_cast<double>(sample) /
                (clearance_samples_per_interval + 1);
            const double elapsed = fraction * timestep;
            const std::array<double, 3> position{
                state[0] + state[3] * elapsed +
                    0.5 * control[0] * elapsed * elapsed,
                state[1] + state[4] * elapsed +
                    0.5 * control[1] * elapsed * elapsed,
                state[2] + state[5] * elapsed +
                    0.5 * control[2] * elapsed * elapsed};

            for (int obstacle = 0; obstacle < nmpc_codegen::obstacle_count;
                 ++obstacle) {
                const int offset = 7 + 8 * obstacle;
                Parameters interpolated_parameters =
                    parameters_by_stage[stage];
                for (int axis = 0; axis < 3; ++axis) {
                    interpolated_parameters[offset + axis] +=
                        fraction *
                        (parameters_by_stage[stage][offset + 4 + axis] -
                         parameters_by_stage[stage][offset + axis]);
                }
                minimum_clearance = std::min(
                    minimum_clearance,
                    clearance(position, interpolated_parameters, obstacle));
            }
        }
    }

    valid = valid && minimum_clearance >= safety_margin_m - 1e-5 &&
            maximum_acceleration <= max_acceleration_mps2 + 1e-8;

    const auto first_control = controls[0];
    nmpc_codegen::free_solver(solver);
    nmpc_codegen::free_capsule(solver);
    if (!valid) {
        std::cerr << "C++ acados solve failed or violated clearance/control limits\n";
        return 1;
    }

    std::cout << "C++ acados solve: " << solve_time_ms << " ms wall; N="
              << nmpc_codegen::horizon_steps << ", dt="
              << horizon_seconds / nmpc_codegen::horizon_steps
              << " s, obstacles=" << nmpc_codegen::obstacle_count << '\n';
    std::cout << "C++ acados solve succeeded; minimum clearance including "
              << clearance_samples_per_interval << " inter-sample checks: "
              << minimum_clearance << " m; first command: "
              << first_control[0] << ", " << first_control[1] << ", "
              << first_control[2] << ", " << first_control[3] << '\n';
    return 0;
}

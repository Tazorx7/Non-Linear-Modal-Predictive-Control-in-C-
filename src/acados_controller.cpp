#include "nmpc/acados_controller.hpp"

#include "nmpc/input_validation.hpp"
#include "nmpc_solver_api.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace nmpc {
namespace {

constexpr double safety_margin_m = 0.2;
constexpr double max_acceleration_mps2 = 2.5;
constexpr double max_yaw_rate_rad_s = 1.0;
constexpr double max_input_box_mps2 = 2.0;
constexpr double command_tolerance = 1e-5;
constexpr std::size_t state_size = 7;
constexpr std::size_t control_size = 4;

using SolverState = std::array<double, state_size>;
using SolverControl = std::array<double, control_size>;
using SolverParameters = std::array<double, nmpc_codegen::parameter_count>;

Vector3 add(const Vector3& lhs, const Vector3& rhs) {
    return {lhs.north + rhs.north, lhs.east + rhs.east, lhs.down + rhs.down};
}

Vector3 subtract(const Vector3& lhs, const Vector3& rhs) {
    return {lhs.north - rhs.north, lhs.east - rhs.east, lhs.down - rhs.down};
}

Vector3 scale(const Vector3& value, double factor) {
    return {value.north * factor, value.east * factor, value.down * factor};
}

double norm(const Vector3& value) {
    return std::sqrt(value.north * value.north + value.east * value.east +
                     value.down * value.down);
}

struct SpherePoint {
    Vector3 center;
    double radius_m{};
};

SpherePoint obstacle_at(const ObstaclePrediction& prediction, double time_s) {
    const auto& samples = prediction.samples;
    if (samples.size() == 1 || time_s <= samples.front().time_from_now_s) {
        return {samples.front().center_ned_m, samples.front().radius_m};
    }

    const auto upper = std::lower_bound(
        samples.begin(), samples.end(), time_s,
        [](const ObstacleSample& sample, double time) {
            return sample.time_from_now_s < time;
        });
    if (upper == samples.end()) {
        return {samples.back().center_ned_m, samples.back().radius_m};
    }

    const auto& lower = *(upper - 1);
    const double fraction =
        (time_s - lower.time_from_now_s) /
        (upper->time_from_now_s - lower.time_from_now_s);
    return {
        add(lower.center_ned_m,
            scale(subtract(upper->center_ned_m, lower.center_ned_m), fraction)),
        lower.radius_m + fraction * (upper->radius_m - lower.radius_m),
    };
}

double conservative_radius(const ObstaclePrediction& prediction,
                           double start_time_s, double end_time_s,
                           const SpherePoint& start, const SpherePoint& end) {
    double max_radius = std::max(start.radius_m, end.radius_m);
    double max_deviation_m = 0.0;
    const double interval_s = end_time_s - start_time_s;

    for (const auto& sample : prediction.samples) {
        if (sample.time_from_now_s < start_time_s ||
            sample.time_from_now_s > end_time_s) {
            continue;
        }
        max_radius = std::max(max_radius, sample.radius_m);
        const double fraction =
            interval_s == 0.0
                ? 0.0
                : (sample.time_from_now_s - start_time_s) / interval_s;
        const auto chord_center =
            add(start.center, scale(subtract(end.center, start.center), fraction));
        max_deviation_m =
            std::max(max_deviation_m, norm(subtract(sample.center_ned_m, chord_center)));
    }

    return max_radius + max_deviation_m + safety_margin_m;
}

SolverState solver_state(const VehicleState& state) {
    return {state.position_ned_m.north,
            state.position_ned_m.east,
            state.position_ned_m.down,
            state.velocity_ned_mps.north,
            state.velocity_ned_mps.east,
            state.velocity_ned_mps.down,
            state.yaw_rad};
}

bool finite(const SolverState& state) {
    return std::all_of(state.begin(), state.end(),
                       [](double value) { return std::isfinite(value); });
}

bool finite(const SolverControl& control) {
    return std::all_of(control.begin(), control.end(),
                       [](double value) { return std::isfinite(value); });
}

}  // namespace

struct AcadosController::Impl {
    nmpc_codegen::SolverCapsule* capsule{};

    Impl() : capsule(nmpc_codegen::create_capsule()) {
        if (capsule == nullptr) {
            throw std::runtime_error("failed to allocate acados solver capsule");
        }
        if (nmpc_codegen::create(capsule) != 0) {
            nmpc_codegen::free_capsule(capsule);
            capsule = nullptr;
            throw std::runtime_error("failed to create acados solver");
        }
    }

    ~Impl() {
        if (capsule != nullptr) {
            nmpc_codegen::free_solver(capsule);
            nmpc_codegen::free_capsule(capsule);
        }
    }
};

AcadosController::AcadosController() : impl_(std::make_unique<Impl>()) {}

AcadosController::~AcadosController() = default;

SolveResult AcadosController::solve(const ControlProblem& problem) {
    const auto now = std::chrono::steady_clock::now();
    const InputValidationPolicy policy{
        .max_input_age = std::chrono::milliseconds{100},
        .prediction_horizon_s = nmpc_codegen::horizon_seconds,
    };
    if (validate(problem, now, policy) ||
        problem.obstacle_data.predictions.size() >
            static_cast<std::size_t>(nmpc_codegen::obstacle_count)) {
        return {.status = SolveStatus::invalid_input, .command = {}};
    }

    const auto initial = solver_state(problem.state);
    const double target_yaw =
        initial[6] + std::remainder(problem.reference.yaw_rad - initial[6],
                                    2.0 * std::numbers::pi);
    const double dt =
        nmpc_codegen::horizon_seconds / nmpc_codegen::horizon_steps;

    for (int stage = 0; stage <= nmpc_codegen::horizon_steps; ++stage) {
        const double stage_time_s = stage * dt;
        const double next_time_s = std::min(
            nmpc_codegen::horizon_seconds, stage_time_s + dt);
        SolverParameters parameters{};
        parameters[0] = problem.reference.position_ned_m.north;
        parameters[1] = problem.reference.position_ned_m.east;
        parameters[2] = problem.reference.position_ned_m.down;
        parameters[3] = problem.reference.velocity_ned_mps.north;
        parameters[4] = problem.reference.velocity_ned_mps.east;
        parameters[5] = problem.reference.velocity_ned_mps.down;
        parameters[6] = target_yaw;

        for (int obstacle = 0; obstacle < nmpc_codegen::obstacle_count;
             ++obstacle) {
            const std::size_t offset =
                7 + 8 * static_cast<std::size_t>(obstacle);
            if (static_cast<std::size_t>(obstacle) >=
                problem.obstacle_data.predictions.size()) {
                parameters[offset + 7] = 0.0;
                continue;
            }

            const auto& prediction =
                problem.obstacle_data.predictions[obstacle];
            const auto start = obstacle_at(prediction, stage_time_s);
            const auto end = obstacle_at(prediction, next_time_s);
            parameters[offset] = start.center.north;
            parameters[offset + 1] = start.center.east;
            parameters[offset + 2] = start.center.down;
            parameters[offset + 3] = conservative_radius(
                prediction, stage_time_s, next_time_s, start, end);
            parameters[offset + 4] = end.center.north;
            parameters[offset + 5] = end.center.east;
            parameters[offset + 6] = end.center.down;
            parameters[offset + 7] = 1.0;
        }

        if (nmpc_codegen::update_params(impl_->capsule, stage,
                                        parameters.data()) != 0) {
            return {.status = SolveStatus::solver_failure, .command = {}};
        }

        const double tau = stage_time_s;
        SolverState guess{
            initial[0] + initial[3] * tau,
            initial[1] + initial[4] * tau,
            initial[2] + initial[5] * tau,
            initial[3],
            initial[4],
            initial[5],
            initial[6],
        };
        nmpc_codegen::set(impl_->capsule, stage, "x", guess.data());
        if (stage < nmpc_codegen::horizon_steps) {
            SolverControl control_guess{};
            nmpc_codegen::set(impl_->capsule, stage, "u",
                              control_guess.data());
        }
    }

    SolverState initial_constraint = initial;
    if (nmpc_codegen::set_initial_state(impl_->capsule,
                                        initial_constraint.data()) != 0 ||
        nmpc_codegen::solve(impl_->capsule) != 0) {
        return {.status = SolveStatus::solver_failure, .command = {}};
    }

    SolverState predicted_initial{};
    SolverControl first_control{};
    nmpc_codegen::get(impl_->capsule, 0, "x", predicted_initial.data());
    nmpc_codegen::get(impl_->capsule, 0, "u", first_control.data());
    const double acceleration_magnitude =
        std::sqrt(first_control[0] * first_control[0] +
                  first_control[1] * first_control[1] +
                  first_control[2] * first_control[2]);
    if (!finite(predicted_initial) || !finite(first_control) ||
        std::abs(first_control[0]) >
            max_input_box_mps2 + command_tolerance ||
        std::abs(first_control[1]) >
            max_input_box_mps2 + command_tolerance ||
        std::abs(first_control[2]) >
            max_input_box_mps2 + command_tolerance ||
        acceleration_magnitude >
            max_acceleration_mps2 + command_tolerance ||
        std::abs(first_control[3]) >
            max_yaw_rate_rad_s + command_tolerance) {
        return {.status = SolveStatus::solver_failure, .command = {}};
    }

    return {
        .status = SolveStatus::success,
        .command = {
            .acceleration_ned_mps2 = {
                first_control[0], first_control[1], first_control[2]},
            .yaw_rate_rad_s = first_control[3],
        },
    };
}

}  // namespace nmpc

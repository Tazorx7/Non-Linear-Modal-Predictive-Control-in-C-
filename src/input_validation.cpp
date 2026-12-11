#include "nmpc/input_validation.hpp"

#include <cmath>
#include <string>

namespace nmpc {
namespace {

bool finite(const Vector3& value) {
    return std::isfinite(value.north) &&
           std::isfinite(value.east) &&
           std::isfinite(value.down);
}

bool fresh(MonotonicTime sampled_at, MonotonicTime now,
           std::chrono::steady_clock::duration max_age) {
    return sampled_at <= now && now - sampled_at <= max_age;
}

}  // namespace

std::optional<std::string> validate(const ControlProblem& problem,
                                    MonotonicTime now,
                                    const InputValidationPolicy& policy) {
    if (policy.max_input_age < std::chrono::steady_clock::duration::zero() ||
        !std::isfinite(policy.prediction_horizon_s) ||
        policy.prediction_horizon_s <= 0.0) {
        return "input validation policy must have a non-negative age and positive finite horizon";
    }

    if (!finite(problem.state.position_ned_m) ||
        !finite(problem.state.velocity_ned_mps) ||
        !std::isfinite(problem.state.yaw_rad)) {
        return "vehicle state must contain only finite values";
    }
    if (problem.state.frame != CoordinateFrame::local_ned) {
        return "vehicle state must use the local NED frame";
    }
    if (!fresh(problem.state.sampled_at, now, policy.max_input_age)) {
        return "vehicle state timestamp is stale or in the future";
    }

    if (!finite(problem.reference.position_ned_m) ||
        !finite(problem.reference.velocity_ned_mps) ||
        !std::isfinite(problem.reference.yaw_rad)) {
        return "trajectory reference must contain only finite values";
    }
    if (problem.reference.frame != CoordinateFrame::local_ned) {
        return "trajectory reference must use the local NED frame";
    }
    if (!fresh(problem.reference.sampled_at, now, policy.max_input_age)) {
        return "trajectory reference timestamp is stale or in the future";
    }

    if (problem.obstacle_data.frame != CoordinateFrame::local_ned) {
        return "obstacle data must use the local NED frame";
    }
    if (!problem.obstacle_data.coverage_valid) {
        return "obstacle data must confirm coverage of the predicted reachable region";
    }
    if (!fresh(problem.obstacle_data.sampled_at, now, policy.max_input_age)) {
        return "obstacle data timestamp is stale or in the future";
    }

    for (const auto& obstacle : problem.obstacle_data.predictions) {
        if (obstacle.samples.empty()) {
            return "obstacle predictions must contain at least one sample";
        }

        double previous_time = -1.0;
        for (const auto& sample : obstacle.samples) {
            if (!std::isfinite(sample.time_from_now_s) ||
                sample.time_from_now_s < 0.0 ||
                sample.time_from_now_s <= previous_time) {
                return "obstacle prediction times must be finite, non-negative, and strictly increasing";
            }
            if (!finite(sample.center_ned_m) ||
                !std::isfinite(sample.radius_m) ||
                sample.radius_m <= 0.0) {
                return "obstacle samples must have finite centers and positive finite radii";
            }
            previous_time = sample.time_from_now_s;
        }

        if (obstacle.samples.front().time_from_now_s > 1e-9) {
            return "obstacle predictions must start at the current time";
        }
        if (obstacle.samples.size() > 1 &&
            obstacle.samples.back().time_from_now_s + 1e-9 <
                policy.prediction_horizon_s) {
            return "moving obstacle predictions must cover the full prediction horizon";
        }
    }

    return std::nullopt;
}

}  // namespace nmpc

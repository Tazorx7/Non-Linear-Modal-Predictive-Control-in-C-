#include "nmpc/input_validation.hpp"

#include <chrono>
#include <iostream>
#include <limits>

namespace {

using namespace std::chrono_literals;

bool expect_invalid(const nmpc::ControlProblem& problem,
                    nmpc::MonotonicTime now,
                    const nmpc::InputValidationPolicy& policy,
                    const char* description) {
    if (nmpc::validate(problem, now, policy)) {
        return true;
    }
    std::cerr << "Expected invalid input: " << description << '\n';
    return false;
}

nmpc::ControlProblem valid_problem(nmpc::MonotonicTime now) {
    nmpc::ControlProblem problem{};
    problem.state.frame = nmpc::CoordinateFrame::local_ned;
    problem.state.sampled_at = now;
    problem.reference.frame = nmpc::CoordinateFrame::local_ned;
    problem.reference.sampled_at = now;
    problem.obstacle_data.frame = nmpc::CoordinateFrame::local_ned;
    problem.obstacle_data.sampled_at = now;
    problem.obstacle_data.coverage_valid = true;
    problem.obstacle_data.predictions.push_back({
        .samples = {
            {.time_from_now_s = 0.0, .center_ned_m = {}, .radius_m = 0.5},
        },
    });
    return problem;
}

}  // namespace

int main() {
    const auto now = std::chrono::steady_clock::now();
    const nmpc::InputValidationPolicy policy{.max_input_age = 100ms,
                                             .prediction_horizon_s = 2.0};
    auto problem = valid_problem(now);

    if (const auto error = nmpc::validate(problem, now, policy)) {
        std::cerr << "Expected valid input, got: " << *error << '\n';
        return 1;
    }

    auto valid_empty_obstacles = problem;
    valid_empty_obstacles.obstacle_data.predictions.clear();
    if (const auto error = nmpc::validate(valid_empty_obstacles, now, policy)) {
        std::cerr << "Expected covered empty obstacle set to be valid, got: "
                  << *error << '\n';
        return 1;
    }

    auto invalid_state = problem;
    invalid_state.state.yaw_rad = std::numeric_limits<double>::quiet_NaN();
    if (!expect_invalid(invalid_state, now, policy, "non-finite vehicle state")) {
        return 1;
    }

    auto invalid_radius = problem;
    invalid_radius.obstacle_data.predictions.front().samples.front().radius_m = 0.0;
    if (!expect_invalid(invalid_radius, now, policy, "non-positive obstacle radius")) {
        return 1;
    }

    auto invalid_prediction = problem;
    invalid_prediction.obstacle_data.predictions.front().samples.push_back(
        {.time_from_now_s = 0.0, .center_ned_m = {.north = 1.0}, .radius_m = 0.5});
    if (!expect_invalid(invalid_prediction, now, policy,
                        "non-increasing prediction times")) {
        return 1;
    }

    auto stale_obstacle_data = problem;
    stale_obstacle_data.obstacle_data.sampled_at = now - 101ms;
    if (!expect_invalid(stale_obstacle_data, now, policy, "stale obstacle data")) {
        return 1;
    }

    auto stale_state = problem;
    stale_state.state.sampled_at = now - 101ms;
    if (!expect_invalid(stale_state, now, policy, "stale vehicle state")) {
        return 1;
    }

    auto unknown_coverage = problem;
    unknown_coverage.obstacle_data.coverage_valid = false;
    if (!expect_invalid(unknown_coverage, now, policy, "unknown obstacle coverage")) {
        return 1;
    }

    auto short_dynamic_prediction = problem;
    short_dynamic_prediction.obstacle_data.predictions.front().samples = {
        {.time_from_now_s = 0.0, .center_ned_m = {}, .radius_m = 0.5},
        {.time_from_now_s = 1.0, .center_ned_m = {.north = 1.0}, .radius_m = 0.5},
    };
    if (!expect_invalid(short_dynamic_prediction, now, policy,
                        "moving prediction shorter than horizon")) {
        return 1;
    }

    auto empty_prediction = problem;
    empty_prediction.obstacle_data.predictions.front().samples.clear();
    if (!expect_invalid(empty_prediction, now, policy, "empty obstacle prediction")) {
        return 1;
    }

    auto future_reference = problem;
    future_reference.reference.sampled_at = now + 1ms;
    if (!expect_invalid(future_reference, now, policy,
                        "future-dated trajectory reference")) {
        return 1;
    }

    auto invalid_frame = problem;
    invalid_frame.obstacle_data.frame = nmpc::CoordinateFrame::unspecified;
    if (!expect_invalid(invalid_frame, now, policy, "unspecified obstacle frame")) {
        return 1;
    }

    auto invalid_policy = policy;
    invalid_policy.prediction_horizon_s = 0.0;
    if (!expect_invalid(problem, now, invalid_policy, "non-positive horizon")) {
        return 1;
    }

    invalid_policy = policy;
    invalid_policy.max_input_age = -1ms;
    if (!expect_invalid(problem, now, invalid_policy, "negative maximum input age")) {
        return 1;
    }

    return 0;
}

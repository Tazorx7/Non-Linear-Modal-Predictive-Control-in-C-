#pragma once

#include <chrono>
#include <optional>
#include <string>

#include "nmpc/types.hpp"

namespace nmpc {

struct InputValidationPolicy {
    std::chrono::steady_clock::duration max_input_age{std::chrono::milliseconds{100}};
    double prediction_horizon_s{2.0};
};

[[nodiscard]] std::optional<std::string> validate(
    const ControlProblem& problem,
    MonotonicTime now,
    const InputValidationPolicy& policy);

}  // namespace nmpc

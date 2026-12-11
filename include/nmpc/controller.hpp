#pragma once

#include "nmpc/types.hpp"

namespace nmpc {

enum class SolveStatus {
    success,
    invalid_input,
    infeasible,
    solver_failure,
    timeout,
};

struct SolveResult {
    SolveStatus status{SolveStatus::solver_failure};
    ControlCommand command;
};

class Controller {
public:
    virtual ~Controller() = default;
    [[nodiscard]] virtual SolveResult solve(const ControlProblem& problem) = 0;
};

}  // namespace nmpc

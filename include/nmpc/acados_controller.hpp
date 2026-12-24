#pragma once

#include <memory>

#include "nmpc/controller.hpp"

namespace nmpc {

class AcadosController final : public Controller {
public:
    AcadosController();
    ~AcadosController() override;

    AcadosController(const AcadosController&) = delete;
    AcadosController& operator=(const AcadosController&) = delete;

    [[nodiscard]] SolveResult solve(const ControlProblem& problem) override;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace nmpc

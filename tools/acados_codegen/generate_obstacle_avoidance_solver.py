from __future__ import annotations

import os
from pathlib import Path
import subprocess

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


ROOT = Path(__file__).resolve().parents[2]
ACADOS_SOURCE = ROOT / "build" / "_deps" / "acados-src"
ACADOS_INSTALL = ACADOS_SOURCE
OUTPUT = ROOT / "build" / "generated" / "obstacle_avoidance"
OBSTACLE_RADIUS_M = 0.8
SAFETY_MARGIN_M = 0.2
MAX_ACCELERATION_MPS2 = 2.5
MAX_YAW_RATE_RAD_S = 1.0
INITIAL_PATH_HEIGHT_M = 1.4
REFERENCE_PATH_HEIGHT_M = float(
    os.environ.get("NMPC_REFERENCE_PATH_HEIGHT_M", str(INITIAL_PATH_HEIGHT_M))
)
OBSTACLE_COUNT = int(os.environ.get("NMPC_OBSTACLE_COUNT", "2"))
HORIZON_STEPS = int(os.environ.get("NMPC_HORIZON_STEPS", "40"))
HORIZON_SECONDS = float(os.environ.get("NMPC_HORIZON_SECONDS", "4.0"))
MAX_SQP_ITERATIONS = int(os.environ.get("NMPC_MAX_SQP_ITERATIONS", "300"))
HESSIAN_APPROX = os.environ.get("NMPC_HESSIAN_APPROX", "GAUSS_NEWTON")
GLOBALIZATION = os.environ.get("NMPC_GLOBALIZATION", "MERIT_BACKTRACKING")
CLEARANCE_SAMPLES_PER_INTERVAL = 10

if OBSTACLE_COUNT not in (1, 2):
    raise ValueError("NMPC_OBSTACLE_COUNT must be 1 or 2")
if HORIZON_STEPS < 2:
    raise ValueError("NMPC_HORIZON_STEPS must be at least 2")
if not np.isfinite(HORIZON_SECONDS) or HORIZON_SECONDS <= 0.0:
    raise ValueError("NMPC_HORIZON_SECONDS must be finite and positive")
if not np.isfinite(REFERENCE_PATH_HEIGHT_M):
    raise ValueError("NMPC_REFERENCE_PATH_HEIGHT_M must be finite")
if MAX_SQP_ITERATIONS < 1:
    raise ValueError("NMPC_MAX_SQP_ITERATIONS must be positive")
if HESSIAN_APPROX not in {"GAUSS_NEWTON", "EXACT"}:
    raise ValueError("NMPC_HESSIAN_APPROX must be GAUSS_NEWTON or EXACT")
if GLOBALIZATION not in {"MERIT_BACKTRACKING", "FIXED_STEP"}:
    raise ValueError("NMPC_GLOBALIZATION must be MERIT_BACKTRACKING or FIXED_STEP")


def reference_for_stage(stage: int) -> np.ndarray:
    tau = stage / HORIZON_STEPS
    x = -2.0 + 4.0 * (3.0 * tau**2 - 2.0 * tau**3)
    y = REFERENCE_PATH_HEIGHT_M * np.sin(np.pi * tau) ** 2
    vx = 24.0 * tau * (1.0 - tau) / HORIZON_SECONDS
    vy = (
        REFERENCE_PATH_HEIGHT_M
        * np.pi
        * np.sin(2.0 * np.pi * tau)
        / HORIZON_SECONDS
    )
    return np.array([x, y, 0.0, vx, vy, 0.0, 0.0])


def initial_state_guess(stage: int) -> np.ndarray:
    tau = stage / HORIZON_STEPS
    x = -2.0 + 4.0 * (3.0 * tau**2 - 2.0 * tau**3)
    y = INITIAL_PATH_HEIGHT_M * np.sin(np.pi * tau) ** 2
    vx = 24.0 * tau * (1.0 - tau) / HORIZON_SECONDS
    vy = (
        INITIAL_PATH_HEIGHT_M
        * np.pi
        * np.sin(2.0 * np.pi * tau)
        / HORIZON_SECONDS
    )
    return np.array([x, y, 0.0, vx, vy, 0.0, 0.0])


def obstacle_center_for_stage(stage: int, obstacle: int) -> np.ndarray:
    tau = stage / HORIZON_STEPS
    if obstacle == 0:
        return np.array([-0.5 + tau, 0.0, 0.0])
    return np.array([0.0, 5.0, 0.0])


def parameters_for_stage(stage: int) -> np.ndarray:
    parameters = list(reference_for_stage(stage))
    next_stage = min(stage + 1, HORIZON_STEPS)
    for obstacle in range(OBSTACLE_COUNT):
        parameters.extend(obstacle_center_for_stage(stage, obstacle))
        parameters.append(OBSTACLE_RADIUS_M + SAFETY_MARGIN_M)
        parameters.extend(obstacle_center_for_stage(next_stage, obstacle))
        parameters.append(1.0)
    return np.array(parameters)


def minimum_clearance(
    states: np.ndarray, controls: np.ndarray, stage_parameters: np.ndarray
) -> float:
    minimum = float("inf")
    timestep = HORIZON_SECONDS / HORIZON_STEPS
    for stage, state in enumerate(states):
        parameters = stage_parameters[stage]
        for obstacle in range(OBSTACLE_COUNT):
            offset = 7 + 8 * obstacle
            center = parameters[offset : offset + 3]
            radius = parameters[offset + 3] - SAFETY_MARGIN_M
            minimum = min(minimum, np.linalg.norm(state[:3] - center) - radius)

    for stage, control in enumerate(controls):
        start_state = states[stage]
        start_parameters = stage_parameters[stage]
        for sample in range(1, CLEARANCE_SAMPLES_PER_INTERVAL + 1):
            fraction = sample / (CLEARANCE_SAMPLES_PER_INTERVAL + 1)
            elapsed = fraction * timestep
            position = (
                start_state[:3]
                + start_state[3:6] * elapsed
                + 0.5 * control[:3] * elapsed**2
            )
            for obstacle in range(OBSTACLE_COUNT):
                offset = 7 + 8 * obstacle
                start_center = start_parameters[offset : offset + 3]
                end_center = start_parameters[offset + 4 : offset + 7]
                center = start_center + fraction * (end_center - start_center)
                radius = start_parameters[offset + 3] - SAFETY_MARGIN_M
                minimum = min(minimum, np.linalg.norm(position - center) - radius)
    return float(minimum)


def write_cpp_api(solver: AcadosOcpSolver) -> Path:
    library_name = Path(solver.shared_lib_name).name
    prefix = library_name.removeprefix("libacados_solver_").removesuffix(".so")
    prefix = prefix.removeprefix("libacados_ocp_solver_")
    header_name = f"acados_solver_{prefix}.h"
    generated_header = OUTPUT / header_name
    if not generated_header.is_file():
        raise FileNotFoundError(f"generated solver header not found: {generated_header}")

    api_header = OUTPUT / "nmpc_solver_api.hpp"
    macro_prefix = prefix.upper()
    api_header.write_text(
        f"""#pragma once

#include "{header_name}"

namespace nmpc_codegen {{

using SolverCapsule = {prefix}_solver_capsule;
inline constexpr int horizon_steps = {macro_prefix}_N;
inline constexpr int parameter_count = {macro_prefix}_NP;
inline constexpr int obstacle_count = {OBSTACLE_COUNT};
inline constexpr double horizon_seconds = {HORIZON_SECONDS};
inline constexpr double reference_path_height_m = {REFERENCE_PATH_HEIGHT_M};

inline SolverCapsule* create_capsule() {{
    return {prefix}_acados_create_capsule();
}}

inline int create(SolverCapsule* capsule) {{
    return {prefix}_acados_create(capsule);
}}

inline int update_params(SolverCapsule* capsule, int stage, double* values) {{
    return {prefix}_acados_update_params(capsule, stage, values, parameter_count);
}}

inline int solve(SolverCapsule* capsule) {{
    return {prefix}_acados_solve(capsule);
}}

inline int set_initial_state(SolverCapsule* capsule, double* state) {{
    auto* config = {prefix}_acados_get_nlp_config(capsule);
    auto* dims = {prefix}_acados_get_nlp_dims(capsule);
    auto* input = {prefix}_acados_get_nlp_in(capsule);
    auto* output = {prefix}_acados_get_nlp_out(capsule);
    int status = ocp_nlp_constraints_model_set(
        config, dims, input, output, 0, "lbx", state);
    if (status != 0) {{
        return status;
    }}
    return ocp_nlp_constraints_model_set(
        config, dims, input, output, 0, "ubx", state);
}}

inline void get(SolverCapsule* capsule, int stage, const char* field, void* value) {{
    ocp_nlp_out_get(
        {prefix}_acados_get_nlp_config(capsule),
        {prefix}_acados_get_nlp_dims(capsule),
        {prefix}_acados_get_nlp_out(capsule),
        stage,
        field,
        value);
}}

inline void set(SolverCapsule* capsule, int stage, const char* field, void* value) {{
    ocp_nlp_out_set(
        {prefix}_acados_get_nlp_config(capsule),
        {prefix}_acados_get_nlp_dims(capsule),
        {prefix}_acados_get_nlp_out(capsule),
        {prefix}_acados_get_nlp_in(capsule),
        stage,
        field,
        value);
}}

inline int free_solver(SolverCapsule* capsule) {{
    return {prefix}_acados_free(capsule);
}}

inline int free_capsule(SolverCapsule* capsule) {{
    return {prefix}_acados_free_capsule(capsule);
}}

}}  // namespace nmpc_codegen
""",
        encoding="utf-8",
    )
    (OUTPUT / "nmpc_solver.cmake").write_text(
        f'set(NMPC_ACADOS_SOLVER_LIBRARY "{OUTPUT / library_name}")\n'
        f'set(NMPC_ACADOS_INSTALL_DIR "{ACADOS_INSTALL}")\n',
        encoding="utf-8",
    )
    return api_header


def run_cpp_smoke(solver: AcadosOcpSolver) -> None:
    compiler = os.environ.get("CXX", "c++")
    acados_lib = ACADOS_INSTALL / "lib"
    executable = OUTPUT / "cpp_runtime_smoke"
    subprocess.run(
        [
            compiler,
            "-std=c++20",
            "-I",
            str(OUTPUT),
            "-I",
            str(ACADOS_INSTALL / "include"),
            "-I",
            str(ACADOS_INSTALL / "include" / "blasfeo" / "include"),
            "-I",
            str(ACADOS_INSTALL / "include" / "hpipm" / "include"),
            str(Path(__file__).with_name("cpp_runtime_smoke.cpp")),
            str(solver.shared_lib_name),
            "-L",
            str(acados_lib),
            "-lacados",
            "-lhpipm",
            "-lblasfeo",
            f"-Wl,-rpath,{OUTPUT}",
            f"-Wl,-rpath,{acados_lib}",
            "-o",
            str(executable),
        ],
        check=True,
    )
    subprocess.run([str(executable)], check=True)


def build_and_check_solver() -> None:
    if not (ACADOS_SOURCE / "CMakeLists.txt").is_file():
        raise FileNotFoundError(f"acados source not found at {ACADOS_SOURCE}")
    if not (ACADOS_INSTALL / "lib" / "libacados.so").is_file():
        raise FileNotFoundError(f"acados runtime not found at {ACADOS_INSTALL / 'lib'}")

    os.environ["ACADOS_SOURCE_DIR"] = str(ACADOS_SOURCE)

    state = ca.SX.sym("state", 7)
    state_derivative = ca.SX.sym("state_derivative", 7)
    control = ca.SX.sym("control", 4)
    parameters = ca.SX.sym("parameters", 7 + 8 * OBSTACLE_COUNT)

    model = AcadosModel()
    model.name = "nmpc_obstacle_avoidance"
    model.x = state
    model.xdot = state_derivative
    model.u = control
    model.p = parameters
    model.f_expl_expr = ca.vertcat(state[3:6], control[0:3], control[3])
    model.f_impl_expr = state_derivative - model.f_expl_expr
    model.cost_y_expr = ca.vertcat(
        state[0:3] - parameters[0:3],
        state[3:6] - parameters[3:6],
        state[6] - parameters[6],
        control,
    )
    model.cost_y_expr_e = ca.vertcat(
        state[0:3] - parameters[0:3],
        state[3:6] - parameters[3:6],
        state[6] - parameters[6],
    )
    path_constraints = []
    terminal_constraints = []
    timestep = HORIZON_SECONDS / HORIZON_STEPS
    for obstacle in range(OBSTACLE_COUNT):
        offset = 7 + 8 * obstacle
        center = parameters[offset : offset + 3]
        radius_squared = parameters[offset + 3] ** 2
        active = parameters[offset + 7]
        clearance_squared = (
            active * (ca.sumsqr(state[0:3] - center) - radius_squared)
            + (1.0 - active)
        )
        path_constraints.append(clearance_squared)
        terminal_constraints.append(clearance_squared)
        for sample in range(1, CLEARANCE_SAMPLES_PER_INTERVAL + 1):
            fraction = sample / (CLEARANCE_SAMPLES_PER_INTERVAL + 1)
            elapsed = fraction * timestep
            position = (
                state[0:3]
                + state[3:6] * elapsed
                + 0.5 * control[0:3] * elapsed**2
            )
            next_center = parameters[offset + 4 : offset + 7]
            interpolated_center = center + fraction * (next_center - center)
            path_constraints.append(
                active
                * (ca.sumsqr(position - interpolated_center) - radius_squared)
                + (1.0 - active)
            )
    path_constraints.append(
        MAX_ACCELERATION_MPS2**2 - ca.sumsqr(control[0:3])
    )
    model.con_h_expr = ca.vertcat(*path_constraints)
    model.con_h_expr_0 = model.con_h_expr
    model.con_h_expr_e = ca.vertcat(*terminal_constraints)

    ocp = AcadosOcp()
    ocp.model = model
    ocp.parameter_values = parameters_for_stage(0)
    ocp.solver_options.N_horizon = HORIZON_STEPS
    ocp.solver_options.tf = HORIZON_SECONDS
    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.cost.cost_type_e = "NONLINEAR_LS"
    ocp.cost.W = np.diag(
        [10.0, 10.0, 10.0, 1.0, 1.0, 1.0, 2.0, 0.1, 0.1, 0.1, 0.1]
    )
    ocp.cost.W_e = np.diag([10.0, 10.0, 10.0, 1.0, 1.0, 1.0, 2.0])
    ocp.cost.yref = np.zeros(11)
    ocp.cost.yref_e = np.zeros(7)
    ocp.constraints.idxbu = np.arange(4)
    ocp.constraints.lbu = np.array([-2.0, -2.0, -2.0, -1.0])
    ocp.constraints.ubu = np.array([2.0, 2.0, 2.0, 1.0])
    path_constraint_count = (
        OBSTACLE_COUNT * (CLEARANCE_SAMPLES_PER_INTERVAL + 1) + 1
    )
    ocp.constraints.lh = np.zeros(path_constraint_count)
    ocp.constraints.uh = np.full(path_constraint_count, 1e15)
    ocp.constraints.lh_0 = ocp.constraints.lh.copy()
    ocp.constraints.uh_0 = ocp.constraints.uh.copy()
    ocp.constraints.lh_e = np.zeros(OBSTACLE_COUNT)
    ocp.constraints.uh_e = np.full(OBSTACLE_COUNT, 1e15)
    ocp.constraints.x0 = np.array([-2.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
    ocp.solver_options.integrator_type = "ERK"
    ocp.solver_options.nlp_solver_type = "SQP"
    ocp.solver_options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    ocp.solver_options.hessian_approx = HESSIAN_APPROX
    ocp.solver_options.globalization = GLOBALIZATION
    ocp.solver_options.nlp_solver_max_iter = MAX_SQP_ITERATIONS
    ocp.solver_options.tol_stat = 1e-3
    ocp.solver_options.tol_eq = 1e-8
    ocp.solver_options.tol_ineq = 1e-5
    ocp.solver_options.tol_comp = 1e-5
    ocp.code_gen_options.code_export_directory = str(OUTPUT)
    ocp.code_gen_options.acados_lib_path = str(ACADOS_INSTALL / "lib")
    ocp.code_gen_options.json_file = str(OUTPUT / "nmpc_obstacle_avoidance.json")

    OUTPUT.mkdir(parents=True, exist_ok=True)
    solver = AcadosOcpSolver(ocp, verbose=False)
    api_header = write_cpp_api(solver)
    for stage in range(HORIZON_STEPS + 1):
        tau = stage / HORIZON_STEPS
        solver.set(stage, "p", parameters_for_stage(stage))
        state_guess = initial_state_guess(stage)
        solver.set(stage, "x", state_guess)
        if stage < HORIZON_STEPS:
            ax_guess = 24.0 * (1.0 - 2.0 * tau) / HORIZON_SECONDS**2
            ay_guess = (
                2.0 * INITIAL_PATH_HEIGHT_M
                * np.pi**2
                * np.cos(2.0 * np.pi * tau)
                / HORIZON_SECONDS**2
            )
            solver.set(stage, "u", np.array([ax_guess, ay_guess, 0.0, 0.0]))

    status = solver.solve()
    solve_time_ms = 1e3 * float(solver.get_stats("time_tot"))
    nlp_iterations = int(solver.get_stats("nlp_iter"))
    if status != 0:
        solver.print_statistics()
        raise RuntimeError(
            f"acados solve failed with status {status} after {nlp_iterations} "
            f"SQP iterations ({solve_time_ms:.3f} ms)"
        )

    states = np.array(
        [solver.get(stage, "x") for stage in range(HORIZON_STEPS + 1)]
    )
    controls = np.array([solver.get(stage, "u") for stage in range(HORIZON_STEPS)])
    obstacle_parameters = np.array(
        [parameters_for_stage(stage) for stage in range(HORIZON_STEPS + 1)]
    )
    if not np.all(np.isfinite(states)) or not np.all(np.isfinite(controls)):
        raise RuntimeError("acados returned non-finite states or controls")
    clearance = minimum_clearance(states, controls, obstacle_parameters)
    if clearance < SAFETY_MARGIN_M - 1e-5:
        raise RuntimeError(
            "generated trajectory violates obstacle clearance: "
            f"{clearance:.6f} m after {int(solver.get_stats('nlp_iter'))} SQP iterations"
        )
    maximum_acceleration = np.max(np.linalg.norm(controls[:, :3], axis=1))
    if maximum_acceleration > MAX_ACCELERATION_MPS2 + 1e-8:
        raise RuntimeError(
            "acados returned an acceleration above its magnitude limit: "
            f"{maximum_acceleration:.6f} m/s^2"
        )
    if np.any(np.abs(controls[:, 3]) > MAX_YAW_RATE_RAD_S + 1e-8):
        raise RuntimeError("acados returned an out-of-bounds control")

    print(
        f"Configuration: N={HORIZON_STEPS}, dt={HORIZON_SECONDS / HORIZON_STEPS:.3f} s, "
        f"obstacles={OBSTACLE_COUNT}, reference_height={REFERENCE_PATH_HEIGHT_M:.2f} m, "
        f"hessian={HESSIAN_APPROX}, globalization={GLOBALIZATION}, "
        f"max_sqp_iterations={MAX_SQP_ITERATIONS}"
    )
    print(
        f"acados solve: {solve_time_ms:.3f} ms CPU, "
        f"{nlp_iterations} SQP iterations"
    )
    print(
        f"Generated and solved OCP with {OBSTACLE_COUNT} obstacle(s); "
        f"minimum clearance including inter-sample checks: {clearance:.4f} m"
    )
    print(f"First acceleration/yaw-rate command: {controls[0]}")
    print(f"Generated C++ API header: {api_header}")
    run_cpp_smoke(solver)


if __name__ == "__main__":
    build_and_check_solver()

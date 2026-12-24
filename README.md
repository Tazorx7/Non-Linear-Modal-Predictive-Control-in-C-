# NMPC Drone

A C++ foundation for a companion-computer nonlinear model predictive controller for multirotor trajectory tracking and static/dynamic obstacle avoidance. The optional runtime solver is acados, with CasADi and the Python `acados_template` toolchain used for code generation; the generated C solver is called from C++. Flight-stack communication is planned over MAVLink for ArduPilot and PX4.

## Status

The C++ build and core input validation are in place. The acados OCP can be
generated and run from the C++ `AcadosController`, which implements the
`Controller` interface and accepts validated state, reference, and obstacle
inputs. The generated prototype configuration supports one or two spherical
obstacles and uses a fixed horizon selected at code-generation time. The
controller is not yet connected to a vehicle data source; running `nmpc_app`
does not connect to or control a vehicle.

Obstacle predictions use spherical samples in local NED coordinates. A single sample at time zero represents a static obstacle; multiple samples represent a moving obstacle, linearly interpolated and required to cover the prediction horizon. `coverage_valid` must confirm the obstacle data covers the predicted reachable region; an empty obstacle list is accepted only with that confirmation. State, reference, and obstacle timestamps use the host monotonic clock. The initial validation defaults are a 100 ms maximum input age and a 2 s prediction horizon; tune them from SITL measurements before operational use.

## Build and test

Requirements: CMake 3.20 or newer and a C++20 compiler.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

The solver-generation environment is separate from the C++ runtime and uses
Python 3.12 with `uv`:

```sh
uv sync --project tools/acados_codegen --python 3.12
```

Build the pinned acados C runtime and generate, solve, and C++-link the
two-sphere prototype:

```sh
python3.12 tools/acados_codegen/setup_acados.py
python3.12 tools/acados_codegen/run_prototype.py
```

The prototype enforces a 0.2 m obstacle margin at shooting nodes and at 10
interior points per integration interval, plus a 2.5 m/s^2
acceleration-magnitude limit. Python and C++ independently sample the returned
trajectory at those points; this is not a continuous collision guarantee.
The prototype demonstrates replanning around the moving sphere from a
colliding direct-line reference at N=40 and N=80. The N=20 direct-line case
does not converge within 300 SQP iterations and is rejected. The setup
downloads and builds acados under the ignored `build/_deps/` directory.
Python is used only for code generation and the prototype solve; the generated
solver is also called from a C++ smoke executable.

The optional `nmpc_acados` target is not part of the default dependency-free
build. Enable it after generating the solver:

```sh
cmake -S . -B build -DNMPC_ENABLE_ACADOS=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

`AcadosController` validates inputs against a 100 ms age limit and the
generated prediction horizon. It rejects more obstacles than the generated
solver supports, handles empty obstacle sets, sets the measured state as the
OCP initial condition, and returns only a finite command within the generated
input bounds. The current model uses fixed tracking weights, a 0.2 m obstacle
margin, 2.5 m/s² acceleration magnitude limit, and 1 rad/s yaw-rate limit;
these are prototype settings, not flight-validated parameters.
Each controller instance owns mutable solver state and must be called from one
control thread. Executables linking `nmpc_acados` need the acados library
directory on `LD_LIBRARY_PATH`; CTest configures this for the integration test.

### Exploratory solver timings

The generated prototype accepts `NMPC_HORIZON_STEPS`, `NMPC_HORIZON_SECONDS`,
and `NMPC_OBSTACLE_COUNT` (1 or 2). The following C++ solve-call wall times
were collected on this development host, with five fresh-process runs per
configuration, using the current OCP with node and inter-sample obstacle
constraints:

| Horizon steps | Sample time | Obstacles | Median | Maximum observed |
| ---: | ---: | ---: | ---: | ---: |
| 20 | 0.20 s | 1 | 2.61 ms | 2.82 ms |
| 20 | 0.20 s | 2 | 1.95 ms | 3.67 ms |
| 40 | 0.10 s | 1 | 2.88 ms | 4.04 ms |
| 40 | 0.10 s | 2 | 3.41 ms | 5.15 ms |
| 80 | 0.05 s | 2 | 7.76 ms | 8.28 ms |

These are nominal tracking measurements: the analytic initial guess follows
the precomputed arc, and each solve took one SQP iteration. The sampled
minimum clearance was about 0.501 m in all configurations. These are not
worst-case results or a control-rate recommendation.

The direct-line reference (`NMPC_REFERENCE_PATH_HEIGHT_M=0`) challenges the
optimizer to replan around the moving obstacle. These runs used two obstacles;
the successful cases converged in 13 SQP iterations and sampled a minimum
clearance of 0.200 m:

| Horizon steps | Sample time | Result | Median C++ solve | Maximum observed |
| ---: | ---: | --- | ---: | ---: |
| 20 | 0.20 s | Failed to converge (status 2, 300 iterations) | — | — |
| 40 | 0.10 s | Success | 97.43 ms | 107.05 ms |
| 80 | 0.05 s | Success | 146.70 ms | 214.84 ms |

The N=20 result is an unresolved convergence failure, not proof of
infeasibility; the prototype rejects it and does not accept a command. These
challenging-case measurements are also exploratory and show that nominal
timings do not represent solver behavior near obstacles. No worst-case timing
or flight-control rate is established.

Reproduce a case from the project root, then repeat the generated C++ smoke
executable to collect samples:

```sh
NMPC_HORIZON_STEPS=80 NMPC_OBSTACLE_COUNT=2 python3.12 tools/acados_codegen/run_prototype.py
NMPC_HORIZON_STEPS=40 NMPC_OBSTACLE_COUNT=2 NMPC_REFERENCE_PATH_HEIGHT_M=0 python3.12 tools/acados_codegen/run_prototype.py
for trial in 1 2 3 4 5; do
  LD_LIBRARY_PATH=build/_deps/acados-src/lib build/generated/obstacle_avoidance/cpp_runtime_smoke
done
```

Run the scaffold executable:

```sh
./build/nmpc_app
```

## Project layout

- `include/nmpc/`: public controller and data type interfaces.
- `src/`: controller-core implementation.
- `app/`: executable entry point.
- `tests/`: dependency-free tests registered with CTest.
- `tools/acados_codegen/`: isolated `uv` environment for solver generation.
- `PRD.md`: product requirements and implementation plan.
- `TODO.md`: dependency-aware implementation checklist.

## Architecture

The dependency direction is:

```text
app -> controller interface -> input validation and shared data types
acados controller -> controller interface + generated solver
```

`Controller` is the solver boundary. `AcadosController` consumes
`ControlProblem` values and returns a `SolveResult`; generated C solver code is
called from C++. Python is used only for solver code generation, not in the
control loop. MAVLink and autopilot-specific adapters will sit outside the
controller core and are not implemented yet, so the app is only a buildable
entry point.

The generated model is limited to one or two spherical obstacles, fixed
tracking weights, and the point-mass position/velocity/yaw model. It does not
establish real-time performance. It is not flight software.

The validator checks local NED frames, finite state/reference and obstacle values, monotonic input freshness, coverage validity, positive radii, and ordered prediction times spanning the required horizon for moving obstacles. Perception/mapping integration and timestamp conversion from each autopilot or external source remain future work.

## Contributing

Before submitting a change, configure and build the project, then run its tests:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Add focused tests when introducing behavior. Keep the controller core independent of MAVLink and flight-stack details; put those integrations behind adapters. Do not treat this scaffold as flight-ready or connect it to a real vehicle.

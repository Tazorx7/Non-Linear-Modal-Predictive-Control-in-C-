# NMPC Drone

A C++ foundation for a companion-computer nonlinear model predictive controller for multirotor trajectory tracking and static/dynamic obstacle avoidance. The optional runtime solver is acados, with CasADi and the Python `acados_template` toolchain used for code generation; the generated C solver is called from C++. An optional POSIX UDP adapter uses generated MAVLink C headers for loopback ArduPilot SITL communication.

## Status

The C++ build and core input validation are in place. The acados OCP can be
generated and run from the C++ `AcadosController`, which implements the
`Controller` interface and accepts validated state, reference, and obstacle
inputs. The generated prototype configuration supports one or two spherical
obstacles and uses a fixed horizon selected at code-generation time. An
optional loopback-only MAVLink adapter provides local-NED telemetry and
acceleration/yaw-rate setpoints, but it is not wired into `nmpc_app`, does not
change flight modes or arm, and does not establish setpoint acceptance or
vehicle response.

## What remains before an MVP

The current work is a tested prototype, not an end-to-end flight-control
application. The main gaps, in order, are:

1. **Expand model validation and simulation:** deterministic point-mass smoke
   tests cover nominal tracking, a constant disturbance, one static sphere,
   and one time-separated moving crossing obstacle. Add close crossings,
   infeasible routes, fault injection, and validation against SITL; current
   smoke results are not acceptance targets.
2. **Finish the controller lifecycle:** add inactive/ready/active/faulted
   states, deadline handling, safe stop/handoff behavior, and diagnostics
   before composing the solver with MAVLink.
3. **Complete MAVLink integration:** add connection-loss, mode-change, and
   operator-override handling. The adapter is loopback-only, does not enter
   modes, and is not connected to the application control loop.
4. **Complete ArduPilot SITL validation:** the C++ adapter has a disarmed
   telemetry/transmission smoke check; run closed-loop tracking, obstacle,
   and fault scenarios only after lifecycle/handoff behavior is tested.
   Establish cycle budgets and representative worst-case solver timing. The
   N=20 obstacle case still fails with the current default.
5. **Add PX4 support:** select and pin a PX4/SITL version, implement its
   Offboard mode and handoff behavior, and repeat the acceptance scenarios.
6. **Close requirements and release gates:** define obstacle uncertainty and
   coverage, vehicle footprint, measurable tracking/clearance/timing targets,
   supported deployment versions, and finish transitive dependency-license
   review. HIL and any flight testing require separate safety review.

The detailed checklist and evidence are in [TODO.md](./TODO.md); the product
acceptance criteria are in [PRD.md](./PRD.md).

Obstacle predictions use spherical samples in local NED coordinates. A single sample at time zero represents a static obstacle; multiple samples represent a moving obstacle, linearly interpolated and required to cover the prediction horizon. `coverage_valid` must confirm the obstacle data covers the predicted reachable region; an empty obstacle list is accepted only with that confirmation. State, reference, and obstacle timestamps use the host monotonic clock. The initial validation defaults are a 100 ms maximum input age and a 2 s prediction horizon; tune them from SITL measurements before operational use.

## Build and test

The core build requires CMake 3.20 or newer and a C++20 compiler. The optional
acados build additionally requires Git and a C compiler; its code-generation
environment requires Python 3.12 and `uv`. The MAVLink UDP adapter requires a
POSIX/Linux environment.

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

The solver-generation environment is separate from the C++ runtime and uses
Python 3.12 with `uv`:

```sh
uv sync --project tools/acados_codegen --python 3.12 --locked
```

Build the acados v0.6.1 C runtime, then generate, solve, and C++-link the
two-sphere prototype:

```sh
python3.12 tools/acados_codegen/setup_acados.py
python3.12 tools/acados_codegen/run_prototype.py
```

`setup_acados.py` clones acados at tag `v0.6.1` and verifies commit
`de42a54bf31d95bcea907ebc280b6ec678c7bd36` in
`build/_deps/acados-src/`. It updates recursive submodules, configures a
Release build with OpenMP, qpOASES, acados/BLASFEO examples, and unit tests
disabled, and installs into the checkout. `run_prototype.py` invokes the
locked Python environment through `uv`, generates the solver, and runs its C++
smoke test. Both scripts keep generated/build files under the ignored `build/` directory.
The setup script does not reset local changes in an existing checkout; inspect
that checkout before reusing it. Python is used for build setup and code
generation, not in the control runtime.

The prototype enforces a 0.2 m obstacle margin at shooting nodes and at 10
interior points per integration interval, plus a 2.5 m/s^2
acceleration-magnitude limit. Python and C++ independently sample the returned
trajectory at those points; this is not a continuous collision guarantee.
The prototype demonstrates replanning around the moving sphere from a
colliding direct-line reference at N=40 and N=80. The N=20 direct-line case
does not converge within 300 SQP iterations and is rejected. The generated
solver is called from a C++ smoke executable.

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

With acados enabled, CTest also runs deterministic closed-loop smoke
simulations using the prototype point-mass equations at 0.1 s for 20 steps. A
1 m nominal target ended at 0.0014 m position error; with a static 0.1 m sphere
near the route, the run ended at 0.0025 m error and measured 0.20 m minimum
sampled surface clearance. A moving sphere crossing the reference path at a
different time ended at 0.0014 m error and measured 0.6081 m minimum sampled
clearance. With a constant 0.1 m/s^2 eastward plant disturbance, final position
error was 0.0133 m. The plant remains ideal; these smoke results are not flight
or acceptance evidence, and sampled clearance is not a continuous guarantee.

CI runs separate strict-warning jobs for the dependency-free core, the
MAVLink fake-peer adapter test, and the acados controller plus deterministic
simulation tests. It does not yet run SITL or cross-platform acceptance tests.

### Optional MAVLink UDP adapter

The adapter is POSIX/Linux-only and is kept out of the default dependency-free
build. When enabled, CMake fetches the pinned generated MAVLink C headers and
builds the loopback transport plus a local fake-peer test:

```sh
cmake -S . -B build -DNMPC_ENABLE_MAVLINK=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

By default it binds `127.0.0.1:5760`, accepts telemetry only from the configured
system/component IDs (1/1 by default), requests LOCAL_POSITION_NED and ATTITUDE
streams, and reports host-monotonic timestamps. It returns no state if
position, attitude, or heartbeat data is stale or non-finite. Setpoints require
fresh state and heartbeat and contain only local-NED acceleration and yaw rate,
bounded by the prototype's 2.5 m/s² acceleration magnitude and 1 rad/s yaw-rate
limits.
The adapter never arms or changes modes. It learns the remote UDP endpoint from
the first matching heartbeat and ignores packets from other endpoints.
MAVLink setpoint messages have no direct acceptance acknowledgment, so a
successful UDP send is not evidence of vehicle response. See
[THIRD_PARTY_NOTICES.md](./THIRD_PARTY_NOTICES.md) for generated-header
attribution and license terms.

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

For solver comparisons, generation also accepts
`NMPC_HESSIAN_APPROX` (`GAUSS_NEWTON` or `EXACT`),
`NMPC_GLOBALIZATION` (`MERIT_BACKTRACKING` or `FIXED_STEP`), and
`NMPC_MAX_SQP_ITERATIONS` (positive integer). The default configuration remains
Gauss-Newton, merit backtracking, and 300 iterations. On the N=20 two-obstacle
direct-line case, one comparison run per setting found:

| Hessian / globalization | Iteration cap | Result | C++ wall time / clearance |
| --- | ---: | --- | --- |
| Gauss-Newton / merit backtracking | 300 | Status 2 at 300 iterations | no accepted trajectory |
| Gauss-Newton / merit backtracking | 500 | Success at 321 iterations | 3011.59 ms / 0.200 m |
| Gauss-Newton / fixed step | 300 | Success at 24 iterations | 190.65 ms median, 221.29 ms max over 5 runs / 0.200 m |
| Exact / merit backtracking | 300 | QP minimum-step failure at iteration 3 | no accepted trajectory |

Fixed-step also succeeded in single N=40 and N=80 direct-line runs at 13
iterations, but took 189.97 ms and 564.40 ms respectively. These are exploratory
single-run comparisons, not worst-case guarantees. Fixed-step is not selected
as the default: it improves this N=20 case but regresses the observed N=40/80
solve time, and the control-cycle budget is still unknown.

Reproduce a case from the project root, then repeat the generated C++ smoke
executable to collect samples:

```sh
NMPC_HORIZON_STEPS=80 NMPC_OBSTACLE_COUNT=2 python3.12 tools/acados_codegen/run_prototype.py
NMPC_HORIZON_STEPS=40 NMPC_OBSTACLE_COUNT=2 NMPC_REFERENCE_PATH_HEIGHT_M=0 python3.12 tools/acados_codegen/run_prototype.py
NMPC_HORIZON_STEPS=20 NMPC_OBSTACLE_COUNT=2 NMPC_REFERENCE_PATH_HEIGHT_M=0 NMPC_GLOBALIZATION=FIXED_STEP python3.12 tools/acados_codegen/run_prototype.py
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
- `src/`: controller-core and optional transport implementations.
- `app/`: executable entry point.
- `tests/`: core tests and optional acados/MAVLink integration tests.
- `tools/acados_codegen/`: isolated `uv` environment for solver generation.
- `PRD.md`: product requirements and implementation plan.
- `TODO.md`: dependency-aware implementation checklist.

## Architecture

The dependency direction is:

```text
app -> controller interface -> input validation and shared data types
acados controller -> controller interface + generated solver
MAVLink UDP adapter -> shared types + generated MAVLink headers
```

`Controller` is the solver boundary. `AcadosController` consumes
`ControlProblem` values and returns a `SolveResult`; generated C solver code is
called from C++. Python is used for acados build setup and solver generation,
not in the control loop; the controller has no Python runtime dependency. The
optional MAVLink adapter sits outside the controller core. The application
does not yet compose it with a controller or implement
autopilot-specific mode and handoff behavior, so the app remains only a
buildable entry point.

The generated model is limited to one or two spherical obstacles, fixed
tracking weights, and the point-mass position/velocity/yaw model. It does not
establish real-time performance. The MAVLink adapter is not wired to the
controller loop and has not demonstrated SITL actuation; this is not flight
software.

The validator checks local NED frames, finite state/reference and obstacle values, monotonic input freshness, coverage validity, positive radii, and ordered prediction times spanning the required horizon for moving obstacles. Perception/mapping integration and timestamp conversion from each autopilot or external source remain future work.

## Contributing

Before submitting a change, configure and build the project, then run its tests:

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Add focused tests when introducing behavior. Keep the controller core independent of MAVLink and flight-stack details; put those integrations behind adapters. Do not treat this scaffold as flight-ready or connect it to a real vehicle.

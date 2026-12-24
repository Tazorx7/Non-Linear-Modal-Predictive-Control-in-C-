# Project TODO

This is the execution checklist for the companion-computer multirotor NMPC in
[PRD.md](./PRD.md). Keep this list current as work is completed. A checked item
means its tests/evidence exist; it does not imply real-flight readiness.

## Status

- [x] **Scaffold:** establish a C++20/CMake build, controller-facing types,
  input validation, app entry point, and a passing test.
- [x] **ArduPilot SITL discovery:** found `sim_vehicle.py`, MAVProxy, and the
  `arducopter` SITL binary; launcher help runs. The checkout reports
  `AION-Orca-Alpha2-29563-ge96bd9053e-dirty`.
- [x] **ArduPilot SITL telemetry baseline:** launched a disarmed quad with
  `--no-rebuild --no-mavproxy --udp --speedup 1`; received STABILIZE heartbeat
  and LOCAL_POSITION_NED at about 2 Hz after requesting telemetry. Entered
  Guided (custom mode 4) while disarmed and transmitted six zero-acceleration
  local-NED setpoints at 2 Hz; no arming occurred.
- [x] **C++ MAVLink adapter SITL smoke:** while ArduCopter remained in
  STABILIZE and disarmed, received fresh local-NED/attitude telemetry and
  transmitted one zero acceleration/yaw-rate setpoint. No mode or arm command
  was issued; UDP transmission does not prove setpoint acceptance or actuation.
- [x] **PX4 SITL discovery:** no `px4` executable or PX4 checkout was found in
  PATH or the common home-directory locations checked; PX4 setup/version still
  needs to be selected.
- [x] **Initial control contract:** use a 3D point-mass position/velocity/yaw
  state with acceleration/yaw-rate commands; local NED and SI; spherical
  obstacle predictions with static and linearly interpolated moving cases;
  stale/unknown data is rejected.
- [x] **Core input validation:** monotonic timestamps, explicit local-NED
  frames, freshness, obstacle coverage and horizon checks, validation-policy
  checks, and focused tests.
- [x] **Solver architecture decision:** use Python `acados_template` for
  generated solver code; keep the control runtime C++.
- [x] **acados prototype:** generate and solve a two-sphere OCP with a
  stage-varying obstacle, hard node and inter-sample clearance plus
  acceleration constraints, and independent Python/C++ trajectory checks;
  verify using the pinned `uv` environment.
- [x] **C++ controller integration:** implement `AcadosController`, feed the
  validated state/reference/obstacle data into the generated OCP, and test
  empty/single-obstacle inputs plus the measured initial state.
- [x] **Exploratory solver timing:** collect five C++ solve-call samples for
  20/40/80-step horizons and one/two obstacle cases.
- [x] **Collision-challenging prototype benchmark:** demonstrate replanning at
  N=40/80 and record the N=20 non-convergence case.
- [>] **Current active task:** expand deterministic simulation to close-
  crossing, infeasibility, and fault scenarios. The accepted interim contract
  keeps active control disabled; resolve vehicle-specific limits and tested
  handoff behavior before any closed-loop acceptance.

## Triage: recommended order for remaining work

These are dependency-ordered work packages, not independent checkbox batches.
Keep the detailed section checklists below as the evidence record.

1. **Set the operating contract** (sections 1–3): choose supported firmware,
   host/compiler, local-frame conversions, vehicle footprint, obstacle
   uncertainty/coverage, no-solution behavior, and provisional acceptance
   thresholds. Finish transitive license review in parallel. Do not activate a
   controller while these safety inputs remain undefined.
2. **Complete the model and simulation harness** (sections 2, 4, 6): validate
   the discrete dynamics and configurable bounds; extend the ideal point-mass
   plant's nominal, disturbed, static, and time-separated moving-crossing
   scenarios to close interactions, infeasible routes, and fault cases. Use
   these tests to establish measurable clearance/tracking targets before
   closed-loop SITL.
3. **Verify and finish MAVLink integration** (sections 7–9): the disarmed C++
   adapter smoke check is complete. Add explicit connection/mode/override
   reporting, stack-specific conversions, and tested handoff behavior. The
   fake-peer and disarmed smoke tests are not evidence of setpoint acceptance
   or actuation.
   PX4 version selection can proceed in parallel; implement its adapter after
   the shared transport and safety contract are stable.
4. **Add controller lifecycle and fault handling** (section 5): compose solver
   and transport only after their contracts are defined. Require explicit
   activation; bound cycle time; stop publishing stale commands on input,
   solver, deadline, link, mode, or operator faults; emit diagnostics and test
   each path.
5. **Run ArduPilot SITL acceptance and set the budget** (sections 8, 10): run
   nominal tracking, static/moving obstacles, and fault cases; record tracking,
   clearance, freshness, and worst-case cycle metrics. Only then choose a
   publication rate or solver settings. The N=20 direct-line default case
   remains a known convergence failure.
6. **Complete PX4 and cross-stack acceptance** (sections 9–10): pin the PX4
   release/backend, repeat the same scenarios and metrics, verify mode/override/
   handoff behavior, and resolve differences before claiming MVP coverage.
7. **Close release gates** (sections 11–12): make setup, benchmark, and safe
   handoff instructions reproducible; review SITL evidence before HIL. HIL and
   any propeller-on flight test remain separately approved activities.

**Immediate next action:** expand the simulation to infeasible routes and
injected faults, then resolve vehicle-specific targets and handoff behavior.
The current moving-crossing case is time-separated and does not demonstrate
close-interaction robustness. Do not attempt autopilot closed-loop control
until lifecycle, deadline, and handoff behavior are implemented and tested.

## 1. Confirm contracts and measurable targets

- [ ] Record the supported Linux distribution/compiler and exact target
  versions; the local ArduPilot test checkout is commit
  `e96bd9053e6e1ad0b633872590d8ae8a0fe8e450` (nearest tag
  `ArduPilot-4.6.0-beta1-9416-ge96bd9053e`), not yet an approved supported
  release;
  PX4 is not installed in the checked locations.
- [x] Record the accepted interim contract: ArduPilot SITL first; no arming,
  mode changes, or active setpoint control; the 0.2 m solver margin is not a
  flight clearance; vehicle-specific numeric limits remain TBD; faulted tests
  abort without an automatic fallback.
- [x] Confirm the initial model: 3D point-mass position/velocity plus yaw,
  acceleration and yaw-rate inputs, gravity convention, and discretization.
- [x] Specify local NED coordinates, SI units, and a monotonic timestamp clock
  for core input types.
- [ ] Specify angle wrapping and conversion boundaries for telemetry/setpoints
  in the stack adapters.
- [x] Finalize the initial obstacle input semantics: spherical geometry,
  timestamped samples, one sample for static obstacles, linearly interpolated
  moving predictions spanning the horizon, coverage validity, and rejection of
  stale/unknown data.
- [ ] Define confidence/uncertainty handling, maximum obstacle count, and how
  the perception system certifies coverage of the predicted reachable region.
- [ ] Define vehicle footprint, safety clearance, maximum obstacle count, and
  the behavior when no collision-free solution exists.
- [ ] Set provisional control-rate/solver budgets for the solver prototype;
  finalize tracking-error and minimum-clearance thresholds after baseline SITL
  measurements.
- [x] Record preliminary protocol references: ArduPilot Copter Guided-mode
  local-NED setpoints and resend guidance; PX4 Offboard requires a continuous
  setpoint stream (documented 2 Hz minimum) and has a configurable loss failsafe.
- [ ] Confirm exact per-stack control modes, accepted message masks, publication
  rates, operator override handling, and handoff behavior against pinned
  firmware and SITL.

## 2. Complete and validate the core input contract

- [x] Add timestamp and frame metadata to vehicle state, trajectory reference,
  and obstacle data; reject stale, mismatched, non-finite, or malformed input.
- [x] Validate input-age and prediction-horizon policy values; keep the
  initial 100 ms / 2 s defaults provisional pending SITL measurements.
- [ ] Validate all vehicle and controller configuration values and
  cross-field constraints before activation; keep simulation-safe defaults.
- [x] Decide that spherical obstacle samples are the first supported
  geometry, and document the limitation if retained.
- [x] Add focused tests for time ordering, empty predictions, invalid radii,
  stale data, frame mismatch, and invalid horizon/age policy values.

## 3. Prototype acados and CasADi

- [x] Confirm the generation boundary: Python `acados_template` generates
  standalone C solver code; the application links and calls it from C++.
- [x] Pin CasADi 3.8.1 and acados/acados_template v0.6.1/0.5.1 in the
  build-time `uv` project; record upstream licenses for review.
- [x] Pin the acados C runtime to commit
  `de42a54bf31d95bcea907ebc280b6ec678c7bd36`; `setup_acados.py` verifies this
  commit and the README documents the build.
- [ ] Confirm transitive solver dependency licenses.
- [x] Generate a small C++-linkable acados OCP and verify solver generation,
  linking, and a smoke solve without any flight-stack dependency.
- [x] Integrate the generated solver behind the C++ `Controller` interface;
  update the OCP initial-state bounds from live state and allow unused
  generated obstacle slots.
- [x] Measure nominal SQP solve time across 20/40/80-step horizons, 0.20/0.10/
  0.05 s sample times, and one/two sphere constraints with a moving obstacle.
- [x] Benchmark a colliding direct-line reference against the moving obstacle:
  N=40/80 converge with sampled clearance; N=20 reaches the iteration limit
  and is rejected.
- [x] Compare alternative SQP configurations on the difficult direct-line
  case; investigate the N=20 failure without relaxing collision constraints.
  Fixed-step Gauss-Newton converges at N=20 in 24 iterations with 0.2 m
  sampled clearance, but its five-run max was 221 ms; exact Hessian failed
  early, while raising the merit-backtracking cap to 500 converged in 321
  iterations and took about 3 s. Fixed-step also ran slower than the current
  setting in single N=40/80 trials. Keep the current default until a control
  budget and more representative timing data exist.
- [ ] Record worst-case solve time, convergence/failure status, memory, and
  generated-code integration; select settings only after meeting the target
  control-cycle budget.

## 4. Implement the predictive model and optimization problem

- [ ] Implement and test the discrete multirotor translational/yaw model.
- [ ] Implement trajectory tracking costs and configurable state/input limits.
- [ ] Add static and time-varying obstacle-clearance constraints over the full
  prediction horizon, including vehicle footprint and safety margin.
- [ ] Preserve collision constraints as hard constraints; report infeasible
  problems rather than silently relaxing clearance.
- [ ] Test finite outputs, bounds, model discretization, solver status mapping,
  warm-start behavior, and infeasible scenarios.

## 5. Implement controller lifecycle and fault behavior

- [ ] Add explicit inactive, ready, active, and faulted lifecycle transitions;
  start inactive and require explicit activation.
- [ ] Enforce input freshness, solve deadline, and finite/bounded output checks
  on every control cycle.
- [ ] Define behavior for stale/uncertain obstacles, solver failure/timeout,
  infeasibility, missed deadline, telemetry loss, mode change, and operator
  override; never replay a stale command.
- [ ] Emit structured diagnostics and metrics for solver status, cycle time,
  tracking error, obstacle-data age, and predicted/measured clearance.
- [ ] Unit-test lifecycle transitions and every fault path.

## 6. Build a deterministic simulation and test harness

- [x] Add an ideal point-mass test plant that consumes bounded
  acceleration/yaw-rate commands and produces local-NED state.
- [x] Add deterministic 20-step nominal and static-sphere closed-loop smoke
  scenarios; verify command bounds, reduced position error, and sampled
  clearance at the configured prototype margin.
- [x] Add one deterministic moving-obstacle case crossing the reference path
  at a different time; minimum sampled clearance was 0.6081 m. This does not
  establish close-interaction robustness.
- [x] Add one deterministic constant 0.1 m/s^2 eastward plant disturbance;
  final position error was 0.0133 m.
- [ ] Add repeated/varied disturbances, close crossing interactions, narrow
  passages, and infeasible-path scenarios.
- [ ] Add injection for stale/invalid obstacle and state inputs, solver failures,
  deadline misses, and communication faults.
- [x] Report nominal, disturbed, static, and time-separated moving-crossing
  smoke position error and minimum sampled clearance.
- [ ] Define acceptance metrics and report them across scenarios; preserve
  deterministic seeds and test conditions.

## 7. Add shared MAVLink integration

- [x] Select and pin generated MAVLink C headers and document attribution and
  optional build integration.
- [x] Add an optional loopback POSIX UDP adapter that emits a GCS heartbeat,
  requests local-NED telemetry, reports fresh state/mode/armed status, and
  publishes bounded acceleration/yaw-rate setpoints without arming or changing
  modes.
- [ ] Add explicit connection-status and operator-override reporting to the
  shared transport boundary.
- [ ] Validate stack-specific coordinate/frame conversions, connection-loss
  recovery, and non-blocking control-loop behavior.
- [ ] Keep mode-entry, setpoint, and handoff differences in stack-specific
  adapters; do not arm or launch automatically.

## 8. Validate ArduPilot SITL first

- [x] Confirm the installed `arducopter` SITL binary, `sim_vehicle.py`,
  MAVProxy, and checkout version.
- [x] Confirm the quad model and launch the simulator in an isolated output
  directory with `sim_vehicle.py -v ArduCopter -f quad --no-rebuild
  --no-mavproxy --udp --speedup 1 --use-dir <isolated-dir>`.
- [x] Connect in simulation and observe disarmed STABILIZE heartbeat plus
  local NED position telemetry after requesting a 2 Hz stream.
- [x] Enter Guided while disarmed and transmit a zero-acceleration local-NED
  setpoint stream; verify the vehicle stays disarmed.
- [ ] Verify setpoint acceptance/vehicle response in a controlled SITL
  scenario. MAVLink provides no direct acknowledgment for this message, and
  the disarmed baseline cannot verify actuation.
- [x] Exercise the C++ UDP adapter against SITL while disarmed; confirm fresh
  telemetry and one outbound zero-setpoint message. No mode/arm command was
  issued; transmission does not establish acceptance or actuation.
- [ ] Run nominal tracking, static/moving obstacle, operator-mode-change, stale
  input, and link-loss scenarios; record results and timing.
- [ ] Document ArduPilot-specific mode and handoff behavior.

## 9. Add and validate PX4 SITL

- [ ] Confirm supported PX4 SITL version, simulator backend, and launch steps.
- [ ] Implement PX4-specific mode-entry, setpoint, and handoff behavior behind
  the shared MAVLink boundary.
- [ ] Run equivalent nominal, obstacle, and fault-injection scenarios.
- [ ] Document PX4-specific differences and results.

## 10. Set SITL targets and run cross-stack acceptance

- [ ] Use initial ArduPilot and PX4 SITL baselines to agree and document
  tracking-error, minimum-clearance, timing, and scenario acceptance thresholds.
- [ ] Use the same documented trajectories and obstacle scenarios in both
  stacks; compare tracking, clearance, timing, and fault response.
- [ ] Verify configured position, velocity, acceleration, yaw-rate, and
  obstacle-clearance bounds.
- [ ] Require bounded-time exit from active control for all injected faults and
  verify there is no stale-command stream.
- [ ] Resolve failures and rerun the complete acceptance set.

## 11. Finish engineering and operations documentation

- [ ] Document build/dependency setup, code architecture, configuration,
  simulator setup, test commands, supported versions, and known limitations.
- [ ] Add reproducible benchmark and SITL result instructions.
- [ ] Document safe stop/handoff procedures and state clearly that simulation
  success does not establish real-flight safety.

## 12. Gate hardware testing separately

- [ ] Review SITL evidence, timing, failure behavior, and safety procedures
  before considering HIL.
- [ ] Define a hardware-in-the-loop test plan with actuation disabled where
  feasible; do not connect to a real vehicle by default.
- [ ] Treat any propeller-on flight test as a separately approved activity with
  an operator, test site, and dedicated flight-test plan. It is not part of MVP
  acceptance.

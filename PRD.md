# Product Requirements: Companion-Computer NMPC for Multirotors

**Status:** Proposed  
**Date:** 2026-12-11

## 1. Summary

Build a C++ nonlinear model predictive controller (NMPC) for multirotor trajectory tracking and obstacle avoidance. It runs on a companion computer and sends setpoints to the flight controller over MAVLink. The first release supports both PX4 and ArduPilot; the flight controller remains responsible for attitude stabilization, motor mixing, and its own failsafes. Obstacle geometry and motion predictions are supplied by an external perception/mapping system; building that system is out of scope.

Development and acceptance begin in software-in-the-loop (SITL). Real-flight use is explicitly out of scope until simulation, safety behavior, and hardware-in-the-loop testing have been completed.

## 2. Problem and goals

Provide a portable, testable controller that tracks a time-parameterized 3D trajectory while avoiding static and moving obstacles, respecting configured vehicle limits, and integrating with both target autopilots.

The MVP must:

- Track position, velocity, and yaw references for a multirotor in a documented local frame.
- Plan collision-free motion around static and moving obstacles represented by timestamped geometry and motion predictions.
- Reject stale or invalid obstacle data and report when no safe feasible trajectory can be found.
- Replan at a configured control rate using a receding horizon.
- Consume timestamped vehicle state and publish supported MAVLink setpoints.
- Run against PX4 SITL and ArduPilot SITL through explicit stack-specific integration paths.
- Detect invalid/stale state, missed control deadlines, and solver failures; stop sending NMPC setpoints and hand control back according to the configured safe behavior.
- Be reproducible to build, test, and run in simulation from project documentation.

## 3. Users

- **Controls developer:** configures the vehicle model, constraints, objective, and horizon.
- **Autonomy developer/operator:** supplies trajectories and runs the controller in SITL or HIL.

## 4. MVP scope

### Included

- C++ companion-computer application; Linux is the initial runtime target.
- Multirotor trajectory tracking and obstacle avoidance in a local NED frame, with yaw tracking.
- A documented, configurable predictive model and constraints for position, velocity, acceleration, yaw rate, and obstacle clearance.
- An input contract for timestamped obstacle geometry and predicted motion from an external perception/mapping system.
- MAVLink state input and setpoint output, with separate PX4 and ArduPilot compatibility handling where required.
- Parameter validation, structured diagnostics, and explicit controller lifecycle states (inactive, ready, active, faulted).
- SITL scenarios for nominal tracking, static and moving obstacle avoidance, disturbances, constraint limits, stale inputs, and controller faults.
- Automated unit/integration tests and build/run instructions.

### Excluded from MVP

- Fixed-wing or VTOL vehicle models.
- Direct motor/actuator control or replacing the autopilot's inner-loop controllers.
- Autonomous arming, takeoff, landing, or mission planning.
- Onboard perception, mapping, sensor drivers, and obstacle detection/tracking.
- Real-flight certification or a claim that the controller is safe for deployment without operator review and further validation.
- ROS 2 as a required runtime or dependency.

## 5. Proposed behavior

1. The operator configures and validates the vehicle/controller parameters, connects to a supported flight stack, and explicitly activates control.
2. The application accepts a trajectory and timestamped obstacle geometry/motion predictions in the documented local frame, and reads timestamped vehicle state.
3. At each control cycle, the NMPC estimates the future state and obstacle positions, optimizes a bounded acceleration/yaw-rate command over its horizon to track the trajectory without violating configured obstacle-clearance constraints, and emits the first command as a MAVLink setpoint.
4. On termination, invalid or stale vehicle/obstacle input, missed deadlines, solver failure, infeasible collision-free motion, or lost connection, the controller transitions to a faulted/inactive state and follows the documented handoff procedure. It must not continue issuing a previous command indefinitely or silently relax obstacle-clearance constraints.
5. The autopilot's own mode, operator override, and configured failsafes remain authoritative.

The exact setpoint message and mode requirements are stack-specific and must be documented and tested for each supported SITL configuration.

## 6. Functional requirements

### Controller

- Model at minimum position and velocity in 3D, with yaw; document coordinate, unit, gravity, and discretization conventions.
- The initial control interface uses a 3D point-mass position/velocity state with yaw and acceleration/yaw-rate commands; dynamics and discretization are to be validated in simulation.
- Optimize a finite-horizon tracking objective with configurable horizon, timestep, weights, and operational limits.
- Use **acados** as the runtime OCP/NMPC solver, with **CasADi** for symbolic model definition and derivatives; they are complementary tools, not alternatives.
- Generate the acados C solver with the Python `acados_template` toolchain, then link and call the generated solver from the C++ application. Python is build-time/code-generation only, not a control-loop runtime dependency.
- Benchmark the acados SQP-based configuration against the required control-cycle budget and representative static/moving-obstacle cases before fixing solver settings.
- Enforce collision-clearance constraints against static obstacles and time-varying predicted positions of moving obstacles over the prediction horizon, accounting for the configured vehicle footprint and safety margin.
- Treat state, reference, and obstacle data as timestamped, frame-tagged local NED input using a monotonic clock; reject invalid, future-dated, or stale data.
- Initially represent obstacles as spheres: one sample at time zero means static, while multiple time-indexed samples describe a moving obstacle with linear interpolation and coverage through the full prediction horizon.
- Require obstacle data to explicitly confirm coverage of the predicted reachable region; an empty obstacle list is valid only when that coverage is confirmed.
- Report when the obstacle constraints make the optimization infeasible; do not silently drop or soften safety-critical collision constraints to produce a command.
- Enforce configured state/input bounds and reject invalid or inconsistent configuration before activation.
- Produce a bounded command each cycle or report a failure; never report success with an invalid, non-finite, or out-of-bounds command.
- Expose solver status, cycle duration, tracking error, nearest predicted clearance, and obstacle-data age for diagnosis.

### Flight-stack integration

- Support current, documented PX4 and ArduPilot SITL workflows through MAVLink.
- Isolate stack-specific connection, mode-entry, setpoint, and handoff behavior behind clear integration boundaries.
- Confirm required control mode and setpoint acceptance before declaring the controller active.
- Handle operator override, mode changes, and link loss without silently resuming control.
- Document any difference in achievable behavior between the two flight stacks.

Initial integration references to verify against the pinned firmware:

- **ArduPilot Copter:** use Guided mode and evaluate `SET_POSITION_TARGET_LOCAL_NED` for acceleration/velocity setpoints. ArduPilot documents re-sending velocity/acceleration commands at least once per second and stopping after three seconds without a command. See [Copter Commands in Guided Mode](https://ardupilot.org/dev/docs/copter-commands-in-guided-mode.html).
- **PX4:** use Offboard mode with a supported MAVLink setpoint stream active before mode entry and continuously while active. PX4 documents a minimum 2 Hz proof-of-life stream and a configured Offboard-loss failsafe. See [Offboard Mode](https://docs.px4.io/main/en/flight_modes/offboard).

These are protocol starting points, not controller publication rates or validated handoff behavior. Confirm message masks, setpoint semantics, and failsafes in the selected SITL versions before implementation.

### Safety and operations

- Start inactive; require explicit operator activation. Do not arm or launch the vehicle automatically.
- Validate all external trajectory, state, and configuration data before use.
- Validate obstacle geometry, coordinate frame, timestamp, and motion prediction; define and test thresholds for obstacle-data age, state age, control deadline, solver timeout/failure, and link loss.
- Define the behavior for missing, stale, uncertain, or contradictory obstacle data. Unknown space must not be interpreted as clear without an explicit configured policy.
- On a fault, cease NMPC setpoint publication and request or permit a tested safe handoff; report the fault clearly. Exact handoff semantics must be verified per autopilot.
- Do not claim collision avoidance outside the coverage and accuracy of the supplied obstacle data, vehicle model, and tested operating envelope.
- Include a simulation-only default profile and make real-vehicle operation opt-in and visibly documented as unvalidated.

## 7. Non-functional requirements

- Deterministic control-cycle behavior with a configurable rate; the initial target rate and worst-case cycle budget are to be established by SITL benchmarking.
- No unbounded blocking operations in the control loop.
- Clear separation between the controller core and MAVLink/flight-stack integration so the core can be tested without a live vehicle.
- Reproducible C++ build and automated tests on the supported Linux development environment.
- Logs must support diagnosing mode transitions, input freshness, solver outcomes, and command timing without flooding the control loop.

## 8. Acceptance criteria

The MVP is ready for review when all of the following pass:

1. A clean documented build runs the unit and integration test suites.
2. PX4 SITL and ArduPilot SITL each connect, confirm the required control mode, and track the same documented 3D trajectory with yaw.
3. In both stacks, static-obstacle and moving-obstacle SITL scenarios avoid collisions and preserve the configured clearance under documented vehicle, obstacle-prediction, and simulator assumptions.
4. For each stack, tracking error remains within a documented, configurable acceptance envelope in nominal SITL runs; the envelope and test conditions are agreed before implementation.
5. Configured position, velocity, acceleration, yaw-rate, and obstacle-clearance constraints are respected in tests; no command is emitted as successful when the solver reports an infeasible collision-free solution.
6. Injected stale vehicle or obstacle data, solver failure, missed deadline, operator mode change, and link loss each cause a bounded-time transition out of active NMPC control with an observable diagnostic and no stale-command stream.
7. Repeated SITL runs provide recorded tracking error, minimum predicted/measured clearance, control-cycle timing, obstacle-data age, solver status, and fault outcomes sufficient to evaluate performance.
8. Documentation describes frames, the obstacle-input contract, parameters, simulator setup, supported modes, safety limitations, and the explicit procedure to stop/hand off control.

## 9. Validation plan

1. **Unit tests:** model/discretization, frame and unit conversions, obstacle geometry and motion prediction, clearance constraints, parameter validation, command bounds, and lifecycle/fault transitions.
2. **Controller tests:** deterministic scenarios with a simulated plant, including trajectory tracking, static and moving obstacle avoidance, bounded inputs, disturbances, stale/invalid obstacle data, and infeasible collision-free paths.
3. **SITL:** run equivalent nominal, static/moving obstacle, and fault-injection scenarios on PX4 and ArduPilot; record and compare the acceptance metrics.
4. **HIL (later gate):** only after SITL criteria pass, validate timing, telemetry, mode changes, and handoff against target hardware without propellers or actuation enabled where feasible.
5. **Flight testing (separate approval):** requires a dedicated test plan, operator procedures, suitable test site, and review of all simulation/HIL results. Not part of MVP acceptance.

## 10. Risks and open decisions

- **Cross-stack differences:** PX4 Offboard and ArduPilot Guided mode have distinct mode-entry, message, timing, and failsafe behavior. Confirm exact supported firmware versions and MAVLink message combinations before implementation.
- **Model mismatch:** a point-mass translational model may be insufficient at aggressive maneuvers. Start with conservative limits and validate against SITL before expanding the envelope.
- **Obstacle-data quality:** avoidance depends on external geometry, timing, frame alignment, and motion prediction; false, stale, or incomplete data can invalidate collision-clearance results.
- **Optimization complexity:** moving-obstacle constraints increase nonlinearity and solver load; benchmark representative obstacle counts and crossing scenarios against the cycle budget.
- **No feasible route:** the controller needs a tested response when all collision-free trajectories violate vehicle limits or the obstacle data leaves no known safe path.
- **Solver feasibility and timing:** validate acados performance and generated-code integration against the model, license, build, obstacle-count, and control-cycle requirements before fixing solver settings.
- **Tracking envelope and cycle budget:** agree numerical thresholds using the selected SITL vehicle and simulator versions before locking acceptance tests.
- **Handoff semantics:** verify the safe behavior for each flight stack; simply ceasing setpoints may not cause the same outcome on both.
- **Runtime deployment:** confirm target companion-computer OS, architecture, and transport before claiming support beyond Linux development/SITL.

## 11. Implementation sequence

1. Confirm supported autopilot firmware/SITL versions, coordinate conventions, setpoint interfaces, obstacle-input contract, initial vehicle model, and provisional timing budgets. Finalize tracking/clearance acceptance thresholds from initial SITL baselines.
2. Create the C++ build/test skeleton and a flight-stack-independent NMPC core; prototype CasADi model/code generation with the acados solver and benchmark representative obstacle scenarios.
3. Implement and test the vehicle model, static/dynamic obstacle-clearance constraints, configuration validation, obstacle-data validity handling, and controller lifecycle.
4. Add MAVLink state/setpoint handling and ArduPilot integration; verify in the available ArduPilot SITL environment.
5. Add PX4-specific integration and verify the same core and scenarios in PX4 SITL.
6. Add obstacle and fault injection, clearance/timing metrics, and cross-stack acceptance runs; document reproducible operation.
7. Review results before considering HIL or any real-flight plan.

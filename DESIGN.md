# Design and reconstruction guide

This document describes the structure, the key algorithms, and the decisions behind ugv-nav in
enough depth that another engineer could rebuild it. The [README](README.md) is the user-facing
quickstart; this is the architecture spec and rationale. Where a decision cost iterations to get right, the reasoning is
recorded so it does not have to be rediscovered.

## 1. Purpose and scope

Low-level trajectory-tracking control for **Ackermann** (car-like) and **skid-steer** (differential/tracked) vehicles,
driving a simulated plant to a commanded heading+speed or along waypoints, over **terrain** (grade) and **variable
surface friction** (wet/icy/muddy), with a **browser visualizer** and a **headless** mode. The controller is linear
time-varying MPC solved as a sparse QP.

Deliberately out of scope: contact/tyre dynamics, suspension, load transfer, reverse driving, and (so far) obstacle
avoidance and a global replanner. These are called out as roadmap items in §16.

## 2. Build and toolchain

- **Language/compiler:** C++23, system GCC 13. `and`/`or` spellings, trailing return types, concepts over inheritance.
- **Build:** CMake + Ninja. Presets `gcc-debug`, `gcc-release`, `gcc-asan` (Debug + `-fsanitize=address,undefined`).
  Binary dir `out/build/<preset>`; deps fetched and built per preset in `out/build/<preset>/_deps`. (A shared deps
  dir let presets overwrite each other's OSQP build, so release could link a `-O0` solver.)
- **Toolchain source:** a Spack environment named `ugv-nav` (see `spack.yaml`, activated by `.envrc`) supplies
  cmake, ninja, and LLVM 19 (clang-tidy/clang-format). It does **not** supply the compiler (system g++). This mirrors
  the neighbouring `radix-relay` project; do not use uv/pip for build tools.
- **Dependencies (FetchContent):** Eigen 3.4, OSQP 1.0.0 (`OSQPInt = long long`, `osqpstatic`), nlohmann_json 3.11.3,
  cpp-httplib 0.18.3, Catch2 3.7.1.
- **Gotcha:** cpp-httplib includes `<resolv.h>`, whose `_res` macro breaks Eigen. Any translation unit using both must
  include the Eigen-based headers **before** `httplib.h`.
- **Build discipline:** redirect build/test output to a temp file, check the exit code, and only read the file on
  failure (keeps logs out of the way). Never delete `out/` — rebuilds are expensive.
- **Formatting:** the repo has no checked-in `.clang-format`; the de-facto style is `radix-relay`'s config with
  `PointerAlignment: Left` (`auto&`), 120 columns, Allman braces for functions/classes. An editor-side linter may
  reformat on save.

## 3. Layered architecture

Three layers, following ROS conventions (REP-103 axes, REP-105 frame names):

```mermaid
flowchart TD
  G["<b>Mission / guidance</b><br/>ClosedLoopSimulation + WaypointMission<br/><i>has the map / goal</i>"]
  C["<b>Controller (MPC)</b><br/>tracks a reference; local measurements only<br/><i>no map</i>"]
  P["<b>Plant (simulated)</b><br/>true vehicle: lag, limits, terrain, surface slip<br/><i>ground truth</i>"]
  G -->|"ReferenceTrajectory<br/>(path + v(s), map frame)"| C
  C -->|"ControlInput (a, turn)<br/>zero-order hold @ control rate"| P
  P -->|"VehicleState (measured, + noise)"| C
```

Frames:

| Frame | Meaning | Used for |
|---|---|---|
| `wgs84` / `earth` | latitude/longitude on the WGS-84 ellipsoid (ECEF internally) | waypoint input, telemetry |
| `map` | ENU plane tangent to the ellipsoid at a datum: x east, y north [m], yaw CCW from east | planning, control, simulation |
| `base_link` | vehicle reference point (rear axle Ackermann, centre skid-steer) | vehicle state |

Everything numeric happens in `map`. `control::MapFrame` is the only translation to/from `wgs84`.

### 3a. Closed-loop data flow (with interface types on the edges)

```mermaid
flowchart TD
  CMD["waypoints / heading+speed command<br/>(HTTP /api/* or headless flags)"]
  KN["AppSettings / knobs<br/>(per-vehicle setup)"]
  G["<b>GUIDANCE</b><br/>ClosedLoopSimulation guidance + WaypointMission<br/>Course = Path (Catmull-Rom) + speed v(s)"]
  C["<b>CONTROLLER</b> — MpcController&lt;Model&gt;<br/>compute(): linearize nominal → assemble QP →<br/>warm-start → apply u0 (fallback if unusable)"]
  Q["QpSolver<br/>persistent, in-place OSQP"]
  HK["local_grade_hook<br/>prediction terrain = current local gradient (IMU), no map"]
  PL["<b>PLANT</b> — Ackermann / SkidSteerPlant<br/>actuator lag, traction/power limits,<br/>road load, lateral friction-circle slip"]
  GT["Terrain h(x,y) + SurfaceField μ(x,y)<br/><i>ground truth — controller never sees these</i>"]
  TEL["telemetry JSON → SSE /api/stream → browser / CSV"]

  CMD --> G
  KN -. "pushes config into plant &amp; controller" .-> G
  G -->|"ReferenceTrajectory<br/>(project pose → path, N+1 pts @ profiled v,<br/>reachable-speed ramp + recovery governor)"| C
  C <-->|"QpProblem / QpResult (warm-started)"| Q
  HK -. "each control cycle" .-> C
  C -->|"ControllerOutput: ControlInput command,<br/>predicted states, SolverDiagnostics<br/>zero-order hold @ control_period"| PL
  GT -. "ground truth" .-> PL
  PL -->|"VehicleState (true) → measure() + noise"| C
  PL --> TEL
```

The seams — `ReferenceTrajectory` in, `ControlInput` out, `VehicleState` back — are the only things crossing between
layers. The controller sees a reference and a measured state; it never sees waypoints, the map, or the surface.

### 3b. Module hierarchy (library `src/control/`; an arrow means "depends on")

```mermaid
flowchart TD
  VS["vehicle_state · angles<br/>shared types"]
  MODELS["motion_model (concept, step, linearize)<br/>ackermann_model · skid_steer_model"]
  PHYS["terrain · surface · vehicle_body · slip<br/>terrain_aware_model · local_grade"]
  QP["qp_solver (OSQP) · tracking_controller<br/>mpc_controller — MpcController&lt;Model&gt;"]
  GUID["path · speed_profile · reference (Course)<br/>waypoint_mission"]
  PLANT["vehicle_plant (concept)<br/>ackermann_plant · skid_steer_plant"]
  SIM["closed_loop_simulation<br/>geodesy (MapFrame) · default_tuning"]
  APP["app/ — variant sim, knobs, telemetry,<br/>server, headless"]
  WEB["web/ — dashboard (HTML/CSS/JS)"]

  MODELS --> VS
  PHYS --> MODELS
  QP --> MODELS
  GUID --> VS
  PLANT --> PHYS
  QP --> PHYS
  SIM --> QP
  SIM --> GUID
  SIM --> PLANT
  APP --> SIM
  WEB --> APP
```

### 3c. Concept seams (the three interfaces and who plugs in)

```mermaid
classDiagram
  class MotionModel
  class VehiclePlant
  class TrackingController
  <<concept>> MotionModel
  <<concept>> VehiclePlant
  <<concept>> TrackingController

  MotionModel <|.. AckermannModel
  MotionModel <|.. SkidSteerModel
  MotionModel <|.. TerrainAwareModel~Kinematics~
  VehiclePlant <|.. AckermannPlant
  VehiclePlant <|.. SkidSteerPlant
  TrackingController <|.. MpcController~Model~

  MpcController~Model~ ..> MotionModel : templated on
  ClosedLoopSimulation ..> VehiclePlant : templated on
  ClosedLoopSimulation ..> TrackingController : templated on
  TerrainAwareModel~Kinematics~ ..> MotionModel : wraps + is one
```

The app instantiates `ClosedLoopSimulation<AckermannPlant, MpcController<TerrainAwareModel<AckermannModel>>>` and the
skid-steer equivalent, and wraps the two in `std::variant` (`AnySimulation`), dispatched with `std::visit`.

### 3d. Runtime (app / server / web)

```mermaid
flowchart LR
  B(["browser"])
  S["SimulationServer<br/>jthread sim loop @ time_scale<br/>mutex-guarded state"]
  V["std::variant&lt;<br/>AckermannSimulation,<br/>SkidSteerSimulation&gt;"]
  H["headless_runner<br/>stats + CPU-time WCET + CSV"]

  B -->|"POST /api/… (knobs, heading, waypoints, vehicle,<br/>terrain, surface, preset, action, datum)"| S
  S -->|"GET /api/stream (SSE, 30 Hz frames)"| B
  S -->|"std::visit(step)"| V
  H -->|"drives the same ClosedLoopSimulation"| V
```

> A hard-real-time build would replace the server's mutex with a lock-free handoff so the control loop never blocks on
> the planner or telemetry.

## 4. Core abstractions (the spine of the design)

Three C++ concepts decouple the pieces; there is no inheritance. Adding a vehicle = writing a model + a plant; the QP
code is untouched.

- **`MotionModel`** (`motion_model.hpp`) — the controller's *prediction* model. Requires: `derivative(state,input)`,
  `jacobians(state,input)` (continuous ∂/∂state, ∂/∂input), `turn_limits()`, `coupled_limits()`,
  `feedforward_turn(curvature,speed)`, `feedforward_acceleration(reference,desired)`, `fallback_turn(previous)`. Free
  templates `step()` (RK4) and `linearize()` (A = I+dt·J_z, B = dt·J_u, with the affine term c chosen so the linear
  model reproduces `step()` exactly at the operating point) work for any model.
- **`VehiclePlant`** (`vehicle_plant.hpp`) — the true simulated vehicle. Requires `step(command,dt)`, `reset(state)`,
  `displace(lateral,yaw)`, `state()`, `actuators()`.
- **`TrackingController`** (`tracking_controller.hpp`) — anything that turns a `ControlRequest` into a
  `ControllerOutput`. Requires `compute(request)`, `reset()`, `horizon_steps()`, `step_dt()`.

`MpcController<Model>` is written once and explicitly instantiated for `AckermannModel`, `SkidSteerModel`, and their
`TerrainAwareModel<…>` wrappers. `ClosedLoopSimulation<Plant, Controller>` composes any plant with any controller.

## 5. State and models

Shared state/input for both vehicles (`vehicle_state.hpp`): state `z = [x, y, ψ, v]` (4), input `u = [a, turn]` (2).
`turn` is reinterpreted per vehicle. `state_size`/`input_size` are compile-time constants so per-step blocks are
fixed-size Eigen.

| | Ackermann | Skid-steer |
|---|---|---|
| turn input | steering angle δ | yaw rate ω |
| yaw dynamics | `ψ̇ = v·tanδ / L` | `ψ̇ = ω` |
| turn limits | `|δ|≤δ_max`, `|Δδ|≤δ̇_max·dt` | `|ω|≤ω_max`, `|Δω|≤ω̇_max·dt` |
| coupled limits | none | each track `|v ± ωB/2| ≤ v_track` (soft) |
| curvature feedforward | `δ_ff = atan(Lκ)` | `ω_ff = vκ` |
| pivot at v=0 | no | yes |
| solver-failure fallback | hold steering | ω = 0 |

Both share `ẋ = v cosψ`, `ẏ = v sinψ`, `v̇ = a`. A planar kinematic model's `feedforward_acceleration` returns the
desired acceleration unchanged (no road load); the terrain wrapper (§6) overrides it.

## 6. Physics (plant and prediction)

The controlling principle: **grip only bites when something demands force.** Model the two consequences separately.

**Height field** (`terrain.hpp`): `h(x,y)` = constant grade + a sum of Gaussian hills/hollows. Provides `height`,
`gradient` (∇h), `slope_along(x,y,yaw)` = ∇h·heading (rise/run along travel), and `in_plane_gravity` = the horizontal
map-plane gravitational pull, magnitude `g·sinθ` (θ = atan|∇h|), pointing downhill. Analytic gradients so both plant and
MPC-linearization can use it.

**Point-mass longitudinal body** (`vehicle_body.hpp`): `road_load(body, speed, slope)` = gravity-along-slope + rolling
resistance (ramped in with `tanh` near rest) + aero drag, all per unit mass. `drive_limits` = `{max_drive =
min(μ·g·cosθ, P/(m·v)), max_brake = μ·g·cosθ}` — traction and power caps.

**Surface friction field** (`surface.hpp`): `SurfaceField` = base + Gaussian patches, each giving a `grip` multiplier on
μ and a `drag` multiplier on rolling resistance. `with_surface(body, condition)` returns the body as it behaves locally
(`μ·grip`, `C_rr·drag`). Independent of the height field: flat ground can be slick; mud is sticky (high drag) and
slippery (low grip). This is spatial and plant-side; by itself it only changes how hard you can drive/brake/climb — it
does **not** cause sliding.

**Lateral slip** (`slip.hpp`, `update_lateral_slip`): the only extra DOF. A friction circle on a point mass. The
tyres must supply the lateral force to curve the velocity with the heading (`ω·v`) and to resist the cross-slope pull of
gravity, within the budget left after longitudinal use: `√((μ_eff·g·cosθ)² − a_drive²)`. When demand exceeds budget the
force saturates and a lateral slip velocity accumulates (understeer on a slick corner; downhill drift on a side slope).
With grip to spare the slip is exactly zero, so the motion equals the kinematic path — which keeps every pre-existing
test valid. **Why lateral-only:** a longitudinal skid is collinear with the heading, so it is a *magnitude* reduction a
scalar `speed` already captures (braking is just the `max_brake` cap); only a *direction* divergence needs a new state.

**`TerrainAwareModel<Kinematics>`** (`terrain_aware_model.hpp`) wraps a kinematic model with a terrain + body and itself
satisfies `MotionModel`, so `MpcController<TerrainAwareModel<…>>` predicts grade with no QP change. It: subtracts the
road load from the acceleration derivative; scales map-frame velocity by cosθ (surface speed → horizontal); adjusts the
Jacobians (kinematic analytically, the terrain factors by central differences); and makes `feedforward_acceleration`
add the road load back so climbing a grade is *planned*, not corrected after the fact.

Both plants (`ackermann_plant.*`, `skid_steer_plant.*`) run the kinematic step for the grip case, then add the lateral
slip displacement, and use the surface-effective body for the drive/brake caps and road load. Brakes hold on any slope
they can grip (no roll-back modelled on fall-lines they cannot — only lateral slip is a free velocity).

## 7. The MPC

Sparse **LTV-MPC** (`mpc_controller.cpp`), one QP per SQP iteration (default 1 → real-time-iteration). Decision vector:
`[z_0..z_N, u_0..u_{N-1}, speed slacks (z_1..z_N), coupled-limit slacks (k=0..N-1 for models that have them)]`.

Each control cycle:

1. **Reference** (§8) gives N+1 target points with yaw unwrapped continuous with the vehicle, plus feedforward inputs
   (curvature feedforward and `a_ff` = road load + planned Δv/dt). The *imposed* part of the feedforward (road load,
   curvature) is tracked separately from the speed-plan part.
2. **Nominal trajectory:** previous optimal inputs shifted by elapsed time, rolled out from the measured state with the
   nonlinear model (feedforward on the first solve).
3. **Linearize** along the nominal: `z_{k+1} = A_k z_k + B_k u_k + c_k`.
4. **Cost:** position error split into along-track (`w_lon`) and cross-track (`w_lat`) via the reference tangent/normal;
   heading `w_heading`; speed `w_speed`; terminal states ×`terminal_factor`; input effort vs feedforward; **input-rate
   cost measured against the *imposed* feedforward rate** so planned changes (grade over a crest, curvature into a bend)
   are not penalized as jerk, only speed-plan changes and feedback corrections are; slack penalties (L1+L2).
5. **Constraints:** initial state; dynamics; input bounds; turn-rate bounds; **soft** `0 ≤ v ≤ v_max` (slack, so the QP
   stays feasible when the prediction exceeds the range on a steep slope); soft coupled limits (skid tracks).
6. **Solve** (§12), warm-started; apply `u_0` (ZOH). On an unusable solve: fallback (`fallback_turn`, gentle brake,
   drop warm start).

Key tuning lives in `MpcWeights`/`MpcConfig`; per-vehicle starting points in `default_tuning.hpp` (skid-steer uses lower
turn weights because the turn input is a yaw rate, and a lower cruise speed).

## 8. Guidance

- **Path** (`path.hpp`): centripetal Catmull-Rom spline through waypoints, arc-length sampled, with projection.
- **Speed profile** (`speed_profile.hpp`): `v(s)` from cruise speed and lateral-acceleration limits, then forward
  (accel) and backward (brake) passes. **Grade-aware:** with a `GroundCapability` (terrain + body + limits) the passes
  use the *available* net acceleration (`min(comfort cap, drive limit − road load)`) and deceleration, so speeds that
  the drive cannot deliver uphill or the brakes cannot shed downhill are never planned; an impassable slope plans to
  zero before it.
- **Reference** (`reference.hpp`, `Course::reference_from`): points starting at the measured position's projection,
  advancing along the arc at the profiled speed. Two safeguards that testing made necessary:
  - **Reachable-speed ramp:** the reference speed starts at the measured speed and ramps toward the profile at the
    available acceleration. Without it an unreachable speed target made the MPC *detour across slopes* to gain speed
    faster, using its own terrain model to do so.
  - **Recovery governor** (in `ClosedLoopSimulation::build_reference`): past a 1 m cross-track deadband the reference
    speed is scaled down toward a floor at `recovery_distance`, so a vehicle flung off its path (e.g. sliding on ice)
    slows and rejoins instead of chasing a jumping projection faster. (This is a mitigation. The full fix is §16.)

## 9. Controller inputs: local measurements only (a hard rule)

**The MPC must not hold the terrain or surface map. It uses only local measurements.** The global planner may use the
map; the local controller may not. This is the usual planner/controller split. Grade reaches the controller through
`local_grade_hook` (`local_grade.hpp`), installed via `ClosedLoopSimulation::set_control_hook`. Each control cycle it
sets the prediction model's terrain to a **constant-gradient plane** matching only the *current* local gradient, an IMU
pitch/roll surrogate, assumed to persist over the horizon. This is adaptive MPC: it anticipates the consequences of
present conditions, not the map ahead. The trade-off follows directly: on a constant incline the estimate is exact; on a
sharp ridge crest where the grade reverses it does measurably worse than a map-aware controller would. Friction is **not**
anticipated. The controller carries a nominal μ and only reacts to slip through tracking error (see §16).

## 10. Coordinate frames

`geodesy.hpp` (`MapFrame`): exact `wgs84 ↔ map` via ECEF (geodetic→ECEF→ENU and back, fixed-point latitude iteration);
the tangent-plane projection matches the ground to millimetres within a few km of the datum. A datum (default
Greenwich) anchors the plane; waypoints beyond ~20 km re-anchor it to the first point. Waypoint input (`waypoint_input.*`)
accepts `{"frame":"map"|"wgs84", "points":[...], "closed":bool, "datum":[lat,lon]?}` for both the HTTP API and
`--waypoints FILE`.

## 11. Closed-loop simulation harness

`ClosedLoopSimulation<Plant, Controller>` (`closed_loop_simulation.hpp`): plant integrates at `physics_dt`; controller
runs ZOH every `control_period`; measurement noise (position/yaw/speed) optional; guidance modes `heading_speed` and
`waypoints`; the optional control hook (§9); the recovery governor (§8). `reset()` restarts an active mission on the same
course (watch the emplace-before-copy use-after-free: copy the course out before `emplace`).

## 12. Real-time execution (timing)

Goal: bounded, deterministic controller compute — target ≤1 ms WCET, *no slower* (deterministic rate), not minimal
average. The investigation (instrument first) found and fixed these, in order:

1. **Instrumentation** (`SolverDiagnostics`): split assembly vs solve; track **max** and deadline-misses against
   `MpcConfig::real_time_budget_ms`, not just mean. The tail sets the deadline, not the average.
2. **The tail was the ADMM iteration count**, not our assembly (≈0.06 ms) or the factorization. Fix (`QpSettings`
   defaults): cap `max_iterations` (100), disable `polish`, loosen tolerance to 1e-3 (control-grade). With warm starting
   the solve converges in ~75 iterations, so the cap rarely bites; when it does, the warm-started solution is still
   usable (the RTI trade). Keep `adaptive_rho` on — fixing it hurt the coupled skid-steer solution without helping.
3. **Persistent, in-place solver** (`QpSolver`, `qp_solver.*`): factorize once per problem structure; while the sparsity
   pattern of the Hessian/constraints is unchanged (the usual case) update values in place (`osqp_update_data_mat/vec`),
   skipping the symbolic factorization and per-cycle allocation. A pattern/settings change triggers a one-time re-setup.
   This disproportionately helped skid-steer (bigger QP → bigger setup), roughly halving its mean solve. The controller
   owns one `QpSolver`; `reset()` forgets the factorization.
4. **Measure thread CPU time, not wall clock** (`CLOCK_THREAD_CPUTIME_ID`): wall-clock WCET swung ~2× run-to-run for
   identical work because of OS preemption. CPU time excludes that.
5. **The hard limit is the environment, not the algorithm.** Even CPU time is governed by CPU **frequency**: the dev
   host runs the `powersave` governor at ~1.78 of 4.55 GHz, so the *same work* measures ~2× slower than when the clock
   boosts. Frequency-normalized, both vehicles meet the 1 ms budget (mean compute ~0.2–0.3 ms). A real guarantee needs a
   real-time **execution environment** — `performance` governor, isolated core, `SCHED_FIFO`, `mlockall` — which is
   deployment, not solver surgery. Do not optimize against a `powersave` measurement.

Not yet done (would lower the mean further / harden determinism): allocation-free assembly (minor; assembly is tiny),
cycle- or frequency-normalized reporting, and the condensed (inputs-only dense) QP formulation (§16).

## 13. Application layer

- **`app_settings.*`:** `VehicleKind`, per-vehicle `VehicleSetup{controller_model, plant, mpc, speed_profile}`,
  `AppSettings`, and `make_simulation` returning `std::variant<AckermannSimulation, SkidSteerSimulation>` (`AnySimulation`).
  `apply_settings` pushes settings into a running sim; `install_control_hook` wires the local-grade hook. The planner's
  `GroundCapability` is populated here (planner gets the map; the hook limits the controller to the local gradient).
- **`knobs.*`:** `KnobRegistry` builds the live-tunable set per vehicle; shared knobs act on the active setup;
  vehicle-specific knobs for geometry/limits/body/terrain/surface. Physical limits set both the plant and the MPC.
- **`scenarios.*`, `terrains.*`, `surfaces.*`:** named presets.
- **`telemetry.*`:** frame/course/knobs/terrain/surface JSON (includes grade, grip, slip, lat/lon, solver timing).
- **`simulation_server.*`:** jthread sim loop + cpp-httplib; endpoints `GET/POST /api/knobs`, `/api/heading`,
  `/api/waypoints` (+`/api/datum`), `/api/vehicle`, `/api/terrain`, `/api/surface`, `/api/preset`, `/api/action`,
  `GET /api/course`, `GET /api/stream` (SSE). Holds the `AnySimulation` variant; dispatches with `std::visit`; a
  lock-protected sim state (a real-time build would use a lock-free handoff).
- **`headless_runner.*`, `main.cpp`:** `--headless --vehicle --scenario --heading/--speed --duration --csv --waypoints
  --terrain[-unaware] --surface --datum`; prints per-waypoint results, error/solve-time stats, and the controller
  CPU-time breakdown + deadline misses.
- **`web/`:** plain HTML/CSS/JS (no build step). Canvas world view (shaded-relief terrain + contours, blue/orange
  surface tint, vehicle + tracks + slip), strip charts (shared hover), coordinate-entry panel, live knobs. Palette:
  #338ced actual / #e76624 target / #00a888 command; status good/warning/critical; dark surfaces.

## 14. Testing philosophy

TDD, red→green→refactor. Catch2 **plain** `TEST_CASE`s only — no Gherkin/SCENARIO/nested SECTION (one behaviour per
case). Tests validate behaviour, not implementation. Where a test passed on the first write, a **mutation check**
confirms it actually discriminates (disable the feature, see it fail). Build and run under `gcc-release` and `gcc-asan`
(ASan/UBSan). Unit tests per module + closed-loop acceptance tests (scenarios × terrains × surfaces) + a timing-rate
double that verifies control scheduling.

## 15. Decision log (the non-obvious calls)

- **Shared 4-state/2-input for both vehicles**, turn reinterpreted — one QP, two models.
- **Concepts, not inheritance** — compile-time dispatch, no virtual in the hot loop, `MotionModel` checks at the type
  level. Adding a vehicle touches no QP code.
- **Grade via feedforward, friction via plant** — grade is anticipatable (IMU), friction is not (yet).
- **Slip is lateral-only** — longitudinal skid is a force cap, not a state.
- **Rate cost relative to the imposed feedforward** — otherwise grade/curvature compensation is wrongly damped as jerk.
- **Soft speed bounds and soft coupled limits** — hard versions go infeasible on steep/slick ground near a stop.
- **Controller holds no map** — only the current local gradient; the planner has the map. Adaptive MPC.
- **Instrument before optimizing; measure the tail in CPU time** — the first two guesses about where the millisecond
  went were both wrong, and wall-clock timing and CPU frequency both distorted the measurement.

## 16. Roadmap / deferred (and why)

- **Receding-horizon replanner (next):** a supervisor owns waypoints/goal and *replans a fresh path from the current
  pose* every planner tick (bounded "aggressiveness" rate), handed to the controller over a **lock-free double-buffer**
  so the control loop never blocks. This is the proper fix for the off-path "go faster" behavior (no stale path to
  lose) and gives **obstacle avoidance for free** (the planner routes around obstacles; the controller is unchanged).
- **Impasse evidence from the drive (trigger for replanning):** `find_impasse` judges a route from the map before it
  is driven; nothing reports when the drive itself shows the route cannot be made. The closed loop should report, from
  local measurements only, a **stall** (no progress for some seconds while asking for drive, with the path distance,
  grade and learned grip there) and a **slide off** (cross-track error still growing at the recovery speed floor).
  For now the report is all: a future replanner takes it as the trigger to re-judge the rest of the route with
  `find_impasse` under the learned grip and route around it. Today a stalled vehicle sits silent at the foot of the
  climb until the run ends.
- **Friction anticipation:** the controller should slow *before* a slick corner. Needs (a) online μ̂ estimation from
  observed slip and (b) a soft **friction-circle constraint** in the QP (`|ω·v| ≤ μ̂·g·cosθ`, linearized per step).
  Deferred because the current QP has no consumer of μ — an estimate alone would be dead code.
- **Condensed QP (inputs-only dense) — top priority for the embedded target (§18):** eliminate the state variables via
  the dynamics for a small fixed-size dense QP. Everything becomes stack-allocated fixed-size Eigen (no sparse
  machinery, no `std::vector` assembly allocation, NEON-friendly), and the WCET becomes nearly hand-computable. This is
  the single highest-value step toward a static-memory, deterministic solver on an SoC.
- **Friction anticipation via MPPI (alternative to the QP route):** sampling-based MPC rolling out the slip-capable
  model would get friction anticipation and non-convex handling for free, with fixed (deterministic) per-cycle work.
  The cost is compute — attractive only with a vector unit or FPGA fabric to spare (see §18); on a GPU-less SoC the
  condensed QP is the better fit.
- **Longitudinal backslide, `odom` frame / odometry drift, reverse driving, a dynamic (tyre) model** behind the same
  `MotionModel`/`VehiclePlant` interfaces — all additive, none require touching the QP.

## 17. Suggested reconstruction order

1. `vehicle_state` + `motion_model` + `ackermann_model`; generic `step`/`linearize`; unit-test RK4 and the exact-c
   linearization.
2. `qp_solver` (start one-shot `solve_qp`), `tracking_controller`, then `mpc_controller` for the bare bicycle: tracking
   + input/rate costs + dynamics/input constraints. Get heading-hold working.
3. `path` + `speed_profile` + `reference` + `waypoint_mission`; `closed_loop_simulation` + an `ackermann_plant`. Get
   waypoint following + the scenarios passing.
4. `skid_steer_model`/`_plant`, coupled limits, soft speed bounds; explicit-instantiate the MPC for both.
5. App + web (variant sim, knobs, telemetry, server, headless) for visual evidence.
6. `geodesy` + waypoint frames; `terrain` + `vehicle_body` + `terrain_aware_model` + grade-aware profile + the
   local-measurement `local_grade_hook`; `surface` + `slip`. Add presets and viz.
7. Real-time pass: diagnostics split, bounded-iteration `QpSettings`, persistent in-place `QpSolver`, CPU-time
   measurement. Then the roadmap (§16).

At each step: write the failing test first, mutation-check anything that passes immediately, and keep `gcc-release` and
`gcc-asan` green.

## 18. Deployment target (embedded SoC + FPGA)

The intended target is an **embedded SoC control loop beside an FPGA doing low-level I/O (CANbus)** — no GPU, no ROS,
no heavy middleware. This is *why* the controller is built from scratch and dependency-light rather than on a framework
like ROS 2 / Nav2 (which would drag in DDS, `rclcpp`, lifecycle, pluginlib — none of it WCET-friendly on a bare loop).
The design already points at this target; the remaining work is to make the deployed path static-memory and the WCET a
guarantee rather than an average.

What already fits:

- **The `control/` library has no I/O and no framework** — its dependency surface is just Eigen + a QP solver. The
  viz/server/JSON/httplib all live in `app/` and are a dev-host concern; the deployed image links `control/` only.
- **Concepts, not virtual dispatch** — compile-time, no RTTI, no vtable in the hot loop.
- **Local-measurement controller** — it needs only IMU (grade), wheel speed, and a slip estimate (all on CAN), not a
  map. The map/global planner lives on the application core and feeds reference paths down.
- **Soft constraints in the MPC** pair with **hard limits enforced in firmware/FPGA** as a deterministic safety backstop
  (defense in depth): the FPGA owns CAN, translates `ControlInput` to frames, and clamps to hard actuator limits
  regardless of the optimizer.

What to change for the target (ordered):

1. **Condense to an inputs-only dense QP with static memory** (§16) — removes all hot-path allocation, shrinks and
   hardens the WCET.
2. **Generate/choose an embedded solver for the fixed structure:** OSQP's embedded code-gen (malloc-free, static
   workspace — enabled by our fixed sparsity pattern), or a small embedded solver such as TinyMPC / qpOASES / HPIPM.
3. **Own the execution environment:** fixed CPU clock (not `powersave`), a pinned core, RT scheduling — this dissolves
   the measurement-jitter problem from §12. On silicon that pairs application + real-time cores + FPGA (e.g. a Zynq
   UltraScale+-class MPSoC), the control loop can run on a real-time core for a hard guarantee.
4. **Keep `app/` (viz/HTTP/JSON) out of the deployed image** — dev-host target only.

```mermaid
flowchart LR
  subgraph A["Application core (Linux)"]
    PLAN["global planner / map<br/>receding-horizon replan"]
  end
  subgraph R["Real-time core"]
    MPC["MPC control loop<br/>condensed QP, static memory<br/>bounded WCET"]
  end
  subgraph F["FPGA fabric"]
    IO["CAN I/O + hard actuator limits<br/>+ watchdog (safety backstop)"]
  end
  SENS["IMU · wheel speed · slip (via CAN)"]
  ACT["motor / steering controllers"]

  PLAN -->|"reference path (shared memory / AXI)"| MPC
  MPC -->|"ControlInput (a, turn)"| IO
  IO -->|"CAN frames"| ACT
  SENS -->|"CAN"| IO
  IO -->|"measured state"| MPC
```

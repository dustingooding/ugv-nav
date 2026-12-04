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

Tyre and track contact is modelled quasi-statically (a brush-model slip curve, §6), enough for the controller to learn
the grip from the wheels' slip. Deliberately out of scope: transient tyre dynamics, suspension, load transfer, reverse
driving, and (so far) obstacle avoidance and a global replanner. These are called out as roadmap items in §16.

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
  HK["local_grade_hook<br/>prediction terrain = current local gradient<br/>+ easing grade trend (IMU), no map"]
  PL["<b>PLANT</b> — Ackermann / SkidSteerPlant<br/>actuator lag, power limits, road load,<br/>3D surface contact: brush-model tyre slip"]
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
  PHYS["terrain · surface · vehicle_body · surface_contact<br/>terrain_aware_model · local_grade"]
  QP["qp_solver (OSQP) · tracking_controller<br/>mpc_controller — MpcController&lt;Model&gt;<br/>grip_estimator · disturbance_estimator"]
  GUID["path · dubins · speed_profile · reference (Course)<br/>waypoint_mission"]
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
slippery (low grip). The surface is plant-side ground truth; the controller only learns it (§7).

**Surface contact** (`surface_contact.hpp`, `step_contact`): both plants are a point mass riding the terrain surface in
3D. Gravity, the normal reaction, rolling resistance (∝ normal load), drag and the tyre force act as vectors; the
grip is `μ·N`, so it falls with `cos θ` on a slope.

- **Brush-model slip curve** (`TractionCurve`): a tyre passes force only by slipping. At light force the slip is
  proportional to it, with a stiffness `C` (force per unit normal load per unit slip) that is the same on any ground;
  as the force nears the grip the curve bends over, peaking at a slip of `3μ/C`, so on slick ground sooner. The used
  fraction `u = F/μN` and the slip relative to the peak `s` follow `u = 1 − (1 − s)³`. Past the peak the force falls
  toward the sliding fraction of the grip. Slips along and across the heading combine as fractions of their peaks.
- **Gripping:** while the force that stops all slip across the heading, together with the drive, fits within the
  grip, the mass follows its heading and the wheels run ahead of the ground (behind it braking) by exactly the slip the
  drive needs. The slip ratio is taken over the faster of wheel and ground speed, as tyres define it.
- **Sliding:** past the grip the force comes from the slip along and across the heading. Wheels on a body sliding
  sideways balance their torque (they pass the drive asked, at the slip that takes); torque-driven wheels spin or lock
  only past what the slide can pass, at a rate set by the wheels' rotating mass.
- **Tracks** are speed-controlled: the tracks run at the speed asked and the quasi-static drive is solved by bisection.
  They keep their grip to a higher slip and lose little of it sliding.
- **Steering** turns the body only as fast as the cornering force left after the drive can turn its velocity. A side
  slope's pull adds to that force: turning down the slope the tyres carry more turn than their grip alone, turning up
  it less. Past that the vehicle understeers instead of spinning.
- **No driver aids:** no traction control, no ABS. Brakes and drive hold the mass on any slope they can grip; it never
  rolls backwards.

**Plant sensors** (what a real vehicle reports over CAN): an IMU (longitudinal and lateral acceleration, yaw rate, and
the gravity components across the slope and pressing the vehicle onto the ground), wheel or track speed, the steering
position, and the drive the motors apply (a torque sensor).

**`TerrainAwareModel<Kinematics>`** (`terrain_aware_model.hpp`) wraps a kinematic model with a terrain + body and itself
satisfies `MotionModel`, so `MpcController<TerrainAwareModel<…>>` predicts grade with no QP change. It: subtracts the
road load from the acceleration derivative; scales map-frame velocity by cosθ (surface speed → horizontal); adjusts the
Jacobians (kinematic analytically, the terrain factors by central differences); and makes `feedforward_acceleration`
add the road load back so climbing a grade is *planned*, not corrected after the fact. A `GradeTrend` (how fast the
grade along the heading changes per metre, and how far that holds) lets it predict the slope changing ahead (§9).

Both plants (`ackermann_plant.*`, `skid_steer_plant.*`) wrap `step_contact` with their actuators: actuator lag, power
limits, steering-rate limits (Ackermann), and lagged track drives (skid-steer).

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
   stays feasible when the prediction exceeds the range on a steep slope); soft coupled limits (skid tracks); and a
   **soft friction polygon**: the drive and the tyres' lateral force (`v·ψ̇` linearized along the nominal, less the
   side slope's pull) within `grip_margin` of the learned grip. It is a 16-sided polygon with its corners straight
   ahead, behind and to either side, so pure drive, braking and cornering may use the whole margin; combined
   directions lose at most 2%. (An octagon lost 8%, enough to stall a climb across a side slope.)
6. **Solve** (§12), warm-started; apply `u_0` (ZOH). On an unusable solve: fallback (`fallback_turn`, gentle brake,
   drop warm start).

**Offset-free tracking** (`disturbance_estimator.*`): an unmodelled longitudinal load (mud, a grade the hook missed) is
learned from the speed error and planned with.

**Grip estimation** (`grip_estimator.*`) supplies the polygon's radius from local sensors only. The estimate is the lower
of two ceilings:

- **Evidence:** a slide the sensors confirm (wheels spinning or locked against the ground speed, or the gyro turning
  well short of what the steering asks) puts the tyres at their grip, so the estimate drops at once to what the IMU
  shows they delivered. A cornering shortfall alone is filtered in. Without slides it recovers slowly toward nominal.
- **Caution** on ground not yet felt: it starts low and wears off with time, faster while the vehicle uses most of it
  without sliding, as a driver pulls away gently and pushes harder as the ground holds.
- **The wheels' slip** reads the grip before any slide. On the brush curve a light drive slips in proportion to the
  drive, at the tyre's stiffness at the normal load the IMU senses. How far past that proportion it slips shows how
  much of the grip the drive used. Each reading gives an interval of grip, from the slip-ratio and drive tolerances:
  - a bend that is certain sets both ceilings to the grip it reads (a slide shows only the lower sliding grip, and
    the slip restores the peak);
  - a reading that may be only proportional proves only a lower bound.

  Readings are skipped for a light drive, for a slip that points against the drive (wheels still catching up), and
  while cornering outweighs the drive (the unsensed lateral slip may be taking the grip). Once the slip has read the
  grip, neither time nor hard use raises it further, only what is delivered or a fresh reading.

The drive comes from a `DriveMeasurement {value, tolerance}`: the vehicle's interface reports its best source (torque
sensor, motor current, or a CAN torque estimate) with its uncertainty. Without one the drive is inferred from the IMU
and the learned load, with an unbounded tolerance, so the slip is not read against it.

Key tuning lives in `MpcWeights`/`MpcConfig`; per-vehicle starting points in `default_tuning.hpp` (skid-steer uses lower
turn weights because the turn input is a yaw rate, and a lower cruise speed).

## 8. Guidance

- **Path** (`path.hpp`): centripetal Catmull-Rom spline through waypoints, arc-length sampled, with projection.
- **Speed profile** (`speed_profile.hpp`): `v(s)` from cruise speed and lateral-acceleration limits, then forward
  (accel) and backward (brake) passes. **Grade-aware:** with a `GroundCapability` (terrain + body + limits) the passes
  use the *available* net acceleration (`min(comfort cap, drive limit − road load)`) and deceleration, so speeds that
  the drive cannot deliver uphill or the brakes cannot shed downhill are never planned; an impassable slope plans to
  zero before it. On known ground the plan also keeps its cornering within `grip_margin` of the grip left over from the
  road load and the side slope's pull, and it **allows for the drive's swing**: braking cannot start until the
  controller has swung its drive from holding speed to the braking the plan asks for, at `drive_swing_rate` (the rate
  its jerk weight allows), so each speed is no faster than the plan asks for where the vehicle will be by then. Up a
  climb into a crest that swing is long. Braking keeps a **brake margin** (`brake_margin`, 0.8 of the brakes' limit)
  for the controller to catch up with the plan when it arrives faster. Where only the whole of the brakes can hold a
  descent the plan holds speed there, and where even they cannot it speeds up by what gravity outpulls them, so the
  margin never makes a passable descent look impassable.
- **Impasse check** (`find_impasse`): drives the profile from rest within `drive_grip_margin` (the controller's own grip
  margin) and reports the first climb the drive cannot carry it up, momentum included, or descent the brakes cannot
  hold. The headless runner prints the verdict.
- **Reference** (`reference.hpp`, `Course::reference_from`): points starting at the measured position's projection,
  advancing along the arc at the profiled speed. Two safeguards that testing made necessary:
  - **Reachable-speed ramp:** the reference speed starts at the measured speed and ramps toward the profile at the
    available acceleration. Without it an unreachable speed target made the MPC *detour across slopes* to gain speed
    faster, using its own terrain model to do so.
  - **Gravity floor:** where gravity outpulls the whole of the brakes, the reference gathers speed at least as fast
    as gravity forces. A slower reference is one the vehicle could meet only by turning across the slope to shed
    speed, which a lowered speed scale or learned-grip replan would otherwise ask for.
  - **Recovery governor** (in `ClosedLoopSimulation::build_reference`): past a 1 m cross-track deadband the reference
    speed is scaled down toward a floor at `recovery_distance`, so a vehicle flung off its path (e.g. sliding on ice)
    slows and rejoins instead of chasing a jumping projection faster. (This is a mitigation. The full fix is §16.)
  - **Rejoining path** (`Course::rejoining_reference`, `dubins.hpp`): past the deadband and facing away from the
    nearest point of the path, the reference instead follows the shortest forward path (Dubins) from the vehicle's
    pose to the course `2R + cross-track` ahead, turning no tighter than the speed profile's `turning_radius` R, then
    continues along the course. The speed along it is the planned speed at the join, no faster than its turns allow.
    A reference starting at the nearest point only leads a vehicle facing away further off, so the MPC found holding
    still cheapest and never moved. Facing the path, the ordinary reference already brings it back, so it is kept.
    R is 80% of full lock for the Ackermann (about 5.7 m) and 2 m for the skid-steer.
  - **Replanned within the learned grip:** each cycle the speeds ahead are replanned with the controller's grip
    estimate as a ceiling, so the vehicle corners and brakes within what it has felt the ground to be. The window
    reaches as far as stopping from cruise takes, walked along the path so a descent's gravity lengthens it.

## 9. Controller inputs: local measurements only (a hard rule)

**The MPC must not hold the terrain or surface map. It uses only local measurements.** The global planner may use the
map; the local controller may not. This is the usual planner/controller split. Grade reaches the controller through
`local_grade_hook` (`local_grade.hpp`), installed via `ClosedLoopSimulation::set_control_hook`. Each control cycle it
sets the prediction model's terrain to a **constant-gradient plane** matching only the *current* local gradient, an IMU
pitch/roll surrogate. This is adaptive MPC: it anticipates the consequences of present conditions, not the map ahead.

Held over the horizon, the current grade misleads over a crest: the controller keeps driving into the descent. So the
hook also passes the **grade's trend**, how fast the grade along the heading is changing, which the IMU's pitch rate
over the speed measures. It is followed only while it eases the grade toward level, and only as far as level: over a
crest the climb eases off, but how far a steepening grade goes on only a map could say. (Extrapolating a steepening
grade had the skid-steer swerve around a hill it could not climb, because the predicted wall made turning away
cheaper.)

The surface is learned, not mapped: the grip estimator (§7) reads it from the IMU, the wheel speeds, the steering
position and the measured drive. Sensors come with stated tolerances (`MpcConfig::slip_ratio_tolerance`,
`speed_sensing_tolerance`, the drive measurement's own), so a reading the noise could explain is not acted on.

## 10. Coordinate frames

`geodesy.hpp` (`MapFrame`): exact `wgs84 ↔ map` via ECEF (geodetic→ECEF→ENU and back, fixed-point latitude iteration);
the tangent-plane projection matches the ground to millimetres within a few km of the datum. A datum (default
Greenwich) anchors the plane; waypoints beyond ~20 km re-anchor it to the first point. Waypoint input (`waypoint_input.*`)
accepts `{"frame":"map"|"wgs84", "points":[...], "closed":bool, "datum":[lat,lon]?}` for both the HTTP API and
`--waypoints FILE`.

## 11. Closed-loop simulation harness

`ClosedLoopSimulation<Plant, Controller>` (`closed_loop_simulation.hpp`): plant integrates at `physics_dt`; controller
runs ZOH every `control_period`; measurement noise (position/yaw/speed/IMU/wheel speed/drive) optional, and the drive sensor can
be left out (`drive_sensor_tolerance` unset); guidance modes `heading_speed` and
`waypoints`; the optional control hook (§9); the recovery governor and the rejoining path (§8). `reset()` restarts an active mission on the same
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
(ASan/UBSan). Unit tests per module + closed-loop acceptance tests + a timing-rate double that verifies control
scheduling.

The **headless sweep** (`ctest --preset=gcc-release-sweep`) runs every vehicle × scenario × terrain × surface against
`tests/sweep_expectations.txt`. Each combination is expected to be one of:

- `pass`: the planner judges the route traversable and the vehicle completes the mission. A `pass` that fails is a
  controller bug, not an expectation to rewrite.
- `impassable`: the planner judges the route impassable.
- `marginal`: the planner judges it traversable but the drive needs about all of the grip margin (a long climb on mud,
  a side slope steeper than the grip, a climb beyond the drive from a crawl). It is run but not judged, until the
  impasse check can judge such routes (§16).

## 15. Decision log (the non-obvious calls)

- **Shared 4-state/2-input for both vehicles**, turn reinterpreted — one QP, two models.
- **Concepts, not inheritance** — compile-time dispatch, no virtual in the hot loop, `MotionModel` checks at the type
  level. Adding a vehicle touches no QP code.
- **Grade via feedforward, friction learned** — grade is measured (IMU); grip is learned from slides and from the
  wheels' slip, and the plan stays within what was learned.
- **Grip from the slip, not from slides alone** — a slide shows only the sliding grip, after the fact; the brush
  curve's bend shows the peak grip while the tyres still grip.
- **Measurements carry their uncertainty** — the drive comes from the best source the vehicle has, with its tolerance;
  an inferred drive is unbounded, so a reading it could explain is never acted on. (An inferred drive put the learned
  mud load into the slip and dropped the grip falsely.)
- **Plants have no driver aids** — no TCS or ABS; the controller has to manage grip itself.
- **The plan allows for the controller's lag** — the drive cannot swing to braking instantly, so braking is planned
  early enough for the swing; the grade's trend is predicted only toward level.
- **Rate cost relative to the imposed feedforward** — otherwise grade/curvature compensation is wrongly damped as jerk.
- **Soft speed bounds and soft coupled limits** — hard versions go infeasible on steep/slick ground near a stop.
- **Rejoin forwards along a Dubins path, only when facing away** — the controller is unchanged and still tracks a
  reference; guidance gives it one it can reach by driving forwards. Used for every cross-track error, its full-lock
  arcs would brake a vehicle that is merely wide of its line, so it is used only where the ordinary reference fails.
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
- **Braking late into a steepening descent:** the controller feels only the grade where it is and follows only
  easing trends, so as a descent steepens it brakes a little late. Down a flank beyond the brakes (the skid-steer over
  `steep_hill`) that lateness cannot be shed and it turns across the slope, 7–8 m off its path. The fix is to predict
  steepening trends in the controller too, limited so it does not swerve around hills, rather than hand it the grade
  ahead from the map.
- **Judging marginal routes:** `find_impasse` calls a route traversable on momentum where the vehicle cannot carry it
  (a slalom gate at the foot of a climb beyond the drive), on climbs that need about all of the grip margin, and on
  side slopes steeper than the grip; it also misses descents the brakes cannot hold once entered at speed. The sweep
  marks these `marginal` until it can judge them.
- **Condensed QP (inputs-only dense) — top priority for the embedded target (§18):** eliminate the state variables via
  the dynamics for a small fixed-size dense QP. Everything becomes stack-allocated fixed-size Eigen (no sparse
  machinery, no `std::vector` assembly allocation, NEON-friendly), and the WCET becomes nearly hand-computable. This is
  the single highest-value step toward a static-memory, deterministic solver on an SoC.
- **MPPI (alternative to the QP route):** sampling-based MPC rolling out the slip-capable model would get the friction
  limit and non-convex handling for free, with fixed (deterministic) per-cycle work.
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
   local-measurement `local_grade_hook`; `surface` + `surface_contact`; `grip_estimator` + the friction polygon. Add
   presets and viz.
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
- **Local-measurement controller** — it needs only the IMU, wheel speed, steering position and the drive (all on
  CAN), not a map. The map/global planner lives on the application core and feeds reference paths down.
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
  SENS["IMU · wheel speed · steering · drive (via CAN)"]
  ACT["motor / steering controllers"]

  PLAN -->|"reference path (shared memory / AXI)"| MPC
  MPC -->|"ControlInput (a, turn)"| IO
  IO -->|"CAN frames"| ACT
  SENS -->|"CAN"| IO
  IO -->|"measured state"| MPC
```

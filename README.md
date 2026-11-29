# ugv-nav: MPC trajectory tracking for Ackermann and skid-steer

Low-level trajectory-tracking control for **Ackermann-steered** (car-like) and **skid-steered** (tracked or
differential-drive) vehicles. It uses linear time-varying model-predictive
control (LTV-MPC), solved as a sparse quadratic program with [OSQP](https://osqp.org). It drives a simulated vehicle
to a commanded **heading and speed**, or along a smooth path through **waypoints** with a curvature-aware speed
profile. Waypoints can be given in local metres or latitude/longitude. Vehicles drive over terrain (hills, slopes) and
variable surface friction (wet, icy, muddy) — they lose speed climbing, slide on slick corners, and drift down side
slopes, while the controller anticipates only the grade it can measure locally. A browser dashboard shows it running in
real time, has live tuning knobs, and switches vehicle type, terrain and surface at runtime.

C++23 (GCC 13), CMake + Ninja. Dependencies (Eigen 3.4, OSQP 1.0, nlohmann/json, cpp-httplib, Catch2) are fetched
by CMake. The toolchain comes from the `ugv-nav` Spack environment (see `spack.yaml`, activated by `.envrc`).

> **[DESIGN.md](DESIGN.md)** is the architecture spec and reconstruction guide: system diagrams, the concept-based
> design, the physics and MPC formulation, the real-time/WCET work, and the embedded (SoC + FPGA) deployment path — in
> enough depth that another engineer could rebuild it. This README is the user-facing quickstart.

## Build, test, run

```sh
direnv allow                       # or: source .envrc
cmake --preset=gcc-release
cmake --build --preset=gcc-release
ctest --preset=gcc-release
ctest --preset=gcc-release-sweep   # every vehicle × scenario × terrain × surface against tests/sweep_expectations.txt

# Real-time visualizer, then open http://127.0.0.1:8080/
out/build/gcc-release/src/vehicle_sim

# Headless runs: print per-waypoint results and error/solve-time statistics; exit code 0 = objectives met
out/build/gcc-release/src/vehicle_sim --headless --scenario slalom
out/build/gcc-release/src/vehicle_sim --headless --heading 135 --speed 7 --duration 15
out/build/gcc-release/src/vehicle_sim --headless --vehicle skid_steer --scenario hairpins --csv run.csv
out/build/gcc-release/src/vehicle_sim --headless --vehicle skid_steer --heading 120 --speed 0   # pivot in place
out/build/gcc-release/src/vehicle_sim --headless --terrain rolling_hills --scenario s_curve
out/build/gcc-release/src/vehicle_sim --headless --terrain ridge --heading 0 --speed 8 --terrain-unaware
out/build/gcc-release/src/vehicle_sim --headless --surface ice --scenario s_curve        # car slides off the corners
```

Scenarios: `s_curve`, `circuit`, `slalom`, `figure_eight`, `hairpins`. All are closed loops sharing one footprint
(core band x 0..100 m, y 0..40 m), so the vehicle laps continuously and any terrain or surface preset lies over the
course. Vehicles: `ackermann` (default), `skid_steer`.
Terrains: `flat` (default), `rolling_hills`, `ridge`, `incline`, `crater`, `steep_hill` (beyond the drive limits on
purpose: the vehicle stops at its foot). Each is laid over the shared track footprint, so a course runs through the
terrain rather than beside it.

## Coordinate frames and lat/lon waypoints

Frames follow the ROS conventions: REP-103 for axes, REP-105 for frame names.

| Frame | Meaning | Used for |
|---|---|---|
| `wgs84` (`earth`) | latitude/longitude on the WGS-84 ellipsoid (ECEF internally) | waypoint input, telemetry |
| `map` | east-north-up plane tangent to the ellipsoid at a datum: x = east, y = north [m], yaw counter-clockwise from east | planning, control, simulation, drawing |
| `base_link` | the vehicle reference point (rear axle for Ackermann, centre for skid-steer) | vehicle state |

Planning, control and simulation all run in `map`. `control::MapFrame` (`src/control/geodesy.hpp`) is the only
translation between `wgs84` and `map`. It converts exactly via ECEF, and the tangent plane matches the ground to
millimetres within a few kilometres of the datum. There is no `odom` frame yet: the simulation has no odometry
drift, so `map → odom` would always be the identity.

Waypoints can be given in either frame. The format is the same for the `POST /api/waypoints` body and for
`--waypoints FILE` (see `examples/`):

```json
{ "frame": "map",   "closed": true,  "points": [[0, 0], [40, 0], [55, 20]] }
{ "frame": "wgs84", "closed": false, "points": [[40.0, -105.0], [40.0, -104.9997]], "datum": [40.0, -105.0] }
```

The datum is chosen as follows:

- The default datum is Greenwich (`--datum LAT,LON` overrides it). `POST /api/datum {"datum": [lat, lon]}` moves it
  without moving the course in `map`.
- `wgs84` waypoints use the request's `datum` if it has one, otherwise the current datum.
- If any point is more than 20 km from the datum, the datum is re-anchored at the first point and the vehicle
  restarts at the beginning of the course.

In the UI, *Enter coordinates* opens a panel for pasting points in either frame. It is pre-filled with the active
course converted to the selected frame. The readout shows the vehicle's lat/lon.

```sh
out/build/gcc-release/src/vehicle_sim --headless --waypoints examples/wgs84_s_curve.json
```

## Terrain

Terrain is a smooth height field `h(x, y)` over the `map` frame: a constant grade plus Gaussian hills and hollows
(`control::Terrain`). It has analytic gradients, so both the plant and the MPC's linearization can use it. There is no
contact physics. Each vehicle is a point mass on the surface, with planar kinematics:

| Effect | Plant (true vehicle) | MPC prediction (`TerrainAwareModel<Kinematics>`) |
|---|---|---|
| Grade | `−g sin θ` along the heading, θ = atan(∇h · heading) | the *current* local gradient (IMU), held over the horizon |
| Rolling resistance, drag | `C_rr g cos θ`, `½ρ C_dA v²/m` | same (the body is assumed known) |
| Horizontal motion | surface speed × cos θ | same |
| Traction | drive and brakes ≤ μ g cos θ | n/a (handled by the planner) |
| Power | drive ≤ P / (m v) | n/a (handled by the planner) |
| At rest on a slope | held by the brakes; never rolls back | soft `v ≥ 0` keeps the QP feasible |

**The controller never holds the terrain map.** The planner (global) may use it; the MPC (local) may not. Each
control cycle, `local_grade_hook` sets the prediction model's terrain to a *constant-gradient plane* matching only the
gradient the vehicle is on right now, a stand-in for an IMU's pitch and roll, assumed to persist over the ~3 s
horizon. This is adaptive MPC: it anticipates the consequences of present conditions, not the map ahead. On a
constant incline the estimate is exact. On a sharp feature where the grade reverses at a crest, it does worse than a
map-aware controller would, because it never reads the map.

How the controller uses it:

- **Acceleration input is drive acceleration.** The model subtracts the road load, and the feedforward adds it back
  (`MotionModel::feedforward_acceleration`). Climbing a grade is planned, not corrected after the fact.
- **Grade-aware speed planning.** The speed profile's forward and backward passes use the net acceleration
  actually available: `min(comfort cap, min(drive limits) − road load)`, and likewise for braking. Speeds are
  never planned that the drive cannot deliver uphill or the brakes cannot shed downhill. On an impassable slope the
  plan goes to zero before it.
- **Reachable speed reference.** In waypoint mode the reference speed starts at the measured speed and ramps toward
  the profile at the available acceleration. Without this, an unreachable speed target made the MPC detour across
  slopes to gain speed faster, using its own terrain model to do so.
- **Rate cost relative to imposed changes.** The jerk and turn-rate weights penalise input changes beyond those the
  environment imposes: road-load changes over a crest, curvature changes along the path. Grade compensation is not
  smoothed away. Speed-plan changes and feedback corrections still are.
- **Soft speed bounds.** `0 ≤ v ≤ v_max` carries a penalised slack, so the QP stays feasible when the
  prediction says the vehicle cannot hold the slope.

The *Terrain-aware prediction* knob (or `--terrain-unaware`) makes the controller and planner assume flat ground
while the plant still drives the terrain. On a constant incline the local-grade controller holds speed to a
near-zero steady-state error, where a flat-ground controller leaves a persistent deficit (`tests/test_closed_loop.cpp`).

## Surface friction and sliding

Friction is a surface property, a field `μ(x, y)` and rolling-resistance multiplier over the `map` frame
(`control::SurfaceField`), independent of the height field: flat ground can be slick, a hill can be grippy. The key
idea is that **grip only matters when something demands force** — drive, brake, or cornering — so a vehicle going
straight on flat ice keeps coasting. The ice only affects it the moment the vehicle brakes or turns.

Two separable effects, neither needing contact physics:

- **Longitudinal (a force cap).** Drive and braking are bounded by `μ_eff g cos θ`, so on ice the stopping distance
  grows and a slick hill cannot be climbed. This drops out of the surface field scaling the body's `μ` and `C_rr`
  per location; no extra state. `μ_eff = μ · grip(x,y)`, rolling resistance `× drag(x,y)` (mud is sticky: high drag).
- **Lateral (a slip velocity).** The only extra degree of freedom. The tyres must supply the lateral force to
  curve the velocity with the heading (`ω·v`) and resist the cross-slope pull of gravity, within the budget left after
  longitudinal use: `√((μ_eff g cos θ)² − a_drive²)`. When demand exceeds it the force saturates and the vehicle
  slides — understeering wide on a slick corner, drifting downhill across a side slope (`control::update_lateral_slip`,
  shared by both plants). With grip to spare, slip stays zero and the motion is exactly the kinematic path.

This is a point-mass friction-circle model: no tyre curves, slip ratios, suspension or load transfer. The controller
is **unaware of the surface** — it carries a nominal grip and only finds out it is slipping by the tracking error that
results. So on `ice` the car drives into a corner at its normal speed and slides off; slowing down *before* a slick
corner would need online grip estimation feeding a traction constraint in the QP, which is left as a follow-up (see
Modeling limitations).

Surface presets: `dry`, `wet`, `ice`, `mud`, `ice_patches`, `mud_patches` (`--surface NAME`, or the UI selector). The
world view tints slick ground blue and sticky ground orange, and the readout shows live grip and lateral slip.

## Visualizer

- **Vehicle selector** (top bar): switches vehicle type in place. The current pose and guidance carry over (heading
  command or waypoint course), and each type keeps its own tuning.
- **World view**: the vehicle (Ackermann: body with steered front wheels; skid-steer: body, two tracks, and an arrow
  per track proportional to its speed), its trail, and the course shaded by planned speed.
  Each waypoint has a tolerance ring and is marked ✓ or ✗ once passed. The MPC reference (orange dots, one per
  horizon step) and the MPC's predicted trajectory (aqua) are drawn on top. In heading mode, an arrow shows the
  commanded direction.
- **Charts** (rolling 20 s; hover any chart to get a shared crosshair):
  - speed vs target;
  - turn input vs command, with ±limit: steering angle for Ackermann, yaw rate for skid-steer;
  - acceleration vs command, with limits;
  - cross-track error;
  - heading error;
  - QP solve time.
- **Waypoint objectives** table: closest approach to every waypoint and whether it was within tolerance.
- **Controls**:
  - *Waypoints* tab: pick a preset, or use *Draw waypoints*: click to add, right-click to undo, *Drive* to send.
  - *Heading & speed* tab: sliders or arrow keys.
  - Buttons: *Pause*/*Step*, *Reset*, and *Disturb* (shoves the vehicle 1.5 m sideways and 14° off heading).
  - Mouse: scroll to zoom, drag to pan (pans also turn off follow; `F` turns it back on).
- **Tuning knobs**: every parameter below can be changed live. The panel shows the knobs for the active vehicle type.
  Changed knobs are marked with •, and *Restore defaults* resets them all.

## Architecture

```
src/control/              library: no I/O, fully unit tested
  vehicle_state           shared 4-state / 2-input types and limit structs
  motion_model            MotionModel concept; generic RK4 step + discrete linearization (A, B, c)
  ackermann_model         kinematic bicycle (turn input = steering angle δ)
  skid_steer_model        unicycle (turn input = yaw rate ω) with coupled track-speed limits |v ± ωB/2| ≤ v_track
  geodesy                 MapFrame: wgs84 (lat/lon) <-> map (ENU metres) via ECEF; the only frame translation
  terrain                 height field: constant grade + Gaussian hills, analytic gradient, slope, in-plane gravity
  surface                 friction field μ(x,y)/rolling-resistance multiplier; with_surface() for an effective body
  vehicle_body            point-mass longitudinal physics: road load (grade, rolling, drag), traction/power limits
  slip                    point-mass lateral friction-circle slip, shared by both plants
  terrain_aware_model     TerrainAwareModel<Kinematics>: wraps a kinematic model with terrain + body; a MotionModel
  local_grade             local_grade_hook: feeds the controller only the current gradient (IMU), never the map
  vehicle_plant           VehiclePlant concept for the "true" simulated vehicles
  ackermann_plant         steering/drive lags, limits, traction/power, terrain, surface+lateral slip, brake hold
  skid_steer_plant        track mixer: per-track lag, saturation, turn efficiency, terrain, surface+lateral slip
  default_tuning          tuned starting configuration per vehicle type
  path                    centripetal Catmull-Rom spline through waypoints, arc-length sampled; projection
  speed_profile           v(s) limited by cruise speed, lateral accel, grade-aware forward/backward passes
  reference               heading/speed references and Course::reference_from(s) for waypoint following
  qp_solver               thin RAII wrapper over OSQP (Eigen sparse in, status/solution/timing out)
  mpc_controller          MpcController<MotionModel>: QP assembly, SQP iterations, warm start, safe fallback
  waypoint_mission        progress along the course, laps, closest approach per waypoint
  tracking_controller     ControlRequest/ControllerOutput and the TrackingController concept
  closed_loop_simulation  ClosedLoopSimulation<VehiclePlant, TrackingController>: ZOH control, plant at physics rate
src/app/                  vehicle_sim executable: per-vehicle settings and knobs, scenarios, terrain + surface presets,
                          waypoint input (map/wgs84), telemetry JSON, HTTP/SSE server (std::variant over both
                          simulation types), headless runner
examples/                 waypoint files in the map and wgs84 frames
web/                      dashboard (plain HTML/CSS/JS, no build step), served by the executable
tests/                    Catch2 unit tests and closed-loop acceptance tests for both vehicles
```

Everything is composed through concepts rather than base classes:

- `MotionModel` is the controller's prediction model. It supplies the derivative and Jacobians, turn limits, coupled
  linear limits, the curvature feedforward and the fallback turn command.
- `MpcController<Model>` is written once and explicitly instantiated for `AckermannModel` and `SkidSteerModel`.
  Adding a vehicle type means writing a new model and plant; the QP code stays as it is.
- `ClosedLoopSimulation` takes any `VehiclePlant` and `TrackingController`. `tests/test_simulation_timing.cpp` injects
  a counting test double to verify control-rate scheduling.

## MPC formulation

State `z = [x, y, ψ, v]` (reference-point position, heading, speed). Input `u = [a, turn]`. Both vehicles share
`ẋ = v cos ψ`, `ẏ = v sin ψ`, `v̇ = a` and differ in the turn input:

| | Ackermann | Skid-steer |
|---|---|---|
| Reference point | rear axle | geometric center |
| Turn input | steering angle δ | yaw rate ω |
| Yaw dynamics | `ψ̇ = v tan δ / L` | `ψ̇ = ω` |
| Turn limits | `|δ| ≤ δ_max`, `|Δδ| ≤ δ̇_max·dt` | `|ω| ≤ ω_max`, `|Δω| ≤ ω̇_max·dt` |
| Coupled limits | none | each track: `|v ± ω B/2| ≤ v_track` (soft) |
| Curvature feedforward | `δ_ff = atan(L κ)` | `ω_ff = v κ` |
| Can turn at v = 0 | no | yes (pivot) |
| Solver-failure fallback | hold steering, brake gently | ω = 0, brake gently |

The skid-steer plant receives `[a, ω]` and mixes it into track speed targets, `v_l,r = v_sp ∓ ω B/2`. Each track then
lags, is rate-limited and saturates independently, and a turn efficiency below 1 models track slip. The MPC never
sees track speeds directly. The coupled limit lets it trade forward speed for yaw rate, so it does not plan turns
that the tracks cannot produce.

At every control period:

1. **Reference.**
   - Heading mode: constant heading and speed over the horizon. Position is not tracked.
   - Waypoint mode: the measured position is projected onto the path, and N+1 points are generated by advancing
     along the arc at the profiled speed, `s_{k+1} = s_k + v(s_k)·dt`. This is spatial re-anchoring, so the
     reference never runs away from a slow vehicle.
   - Reference yaw is unwrapped to be continuous with the vehicle heading.
   - Feedforward inputs are the model's curvature feedforward (above) and `a_ff = Δv_ref / dt`.
2. **Nominal trajectory.** The previous optimal inputs, shifted by the elapsed time, are rolled out from the
   measured state with the nonlinear RK4 model. The first solve uses the feedforward inputs instead.
3. **Linearize** along that trajectory: `z_{k+1} = A_k z_k + B_k u_k + c_k`. The affine term `c_k` makes the
   linear model match RK4 exactly at the nominal point.
4. **Solve the QP** over `[z_0..z_N, u_0..u_{N-1}]`:

   ```
   min  Σ_{k=1..N} ½ (z_k − r_k)ᵀ Q_k (z_k − r_k)       (Q_N scaled by the terminal factor)
      + Σ_{k=0..N-1} ½ (u_k − u_ff,k)ᵀ R (u_k − u_ff,k)
      + Σ_{k=0..N-1} ½ ((u_k − u_{k−1}) / dt)ᵀ R_Δ ((u_k − u_{k−1}) / dt)     (u_{−1} = last applied command)
   s.t. z_0 = measured state
        z_{k+1} = A_k z_k + B_k u_k + c_k
        −a_brake ≤ a_k ≤ a_max,  |turn_k| ≤ turn_max
        |turn_k − turn_{k−1}| ≤ turn_rate_max · dt
        0 ≤ v_k ≤ v_max
        lower ≤ α v_k + β turn_k ± s_k ≤ upper,  s_k ≥ 0       (coupled limits, if the model has any)
   ```

   Coupled-limit slacks `s_k` cost `w_viol·(s + s²)`. The L1 term makes the limit exact whenever it can be met, and
   the slack keeps the QP feasible when the measured state already violates it.

   The position block of `Q_k` is `w_lon·t tᵀ + w_lat·n nᵀ`, where `t` and `n` are the reference tangent and
   normal. Cross-track and along-track errors therefore get separate weights.
5. **SQP iterations > 1** re-linearize around the new solution and solve again. This helps with large heading
   changes.
6. Apply `u_0` (zero-order hold) and warm-start the next solve. If OSQP cannot produce a usable solution, the
   controller applies the model's fallback turn command, brakes gently, and drops the warm start.

Jerk is penalized in the cost rather than hard-constrained. A hard jerk limit combined with `v ≥ 0` can be
infeasible near a stop. As formulated, the QP is feasible from any measured state.

## Tuning knobs

Shared by both vehicles (each vehicle type keeps its own values):

| Group | Knob | Effect |
|---|---|---|
| MPC horizon | Horizon steps N, prediction step | Look-ahead = N·dt (default 3 s). Longer = smoother and anticipates corners; more compute |
| | Control period | How often the QP is solved (default 20 Hz) |
| | SQP iterations | Re-linearizations per solve; helps on aggressive maneuvers |
| Cost weights (log sliders) | Lateral / longitudinal / heading / speed | Tracking stiffness for each error |
| | Acceleration / turn effort | Penalize deviating from feedforward; higher = gentler, more lag |
| | Jerk / turn rate | Smoothness; the turn-rate weight is the main damping knob for weaving |
| | Terminal factor | Extra weight on the end of the horizon; improves stability for short horizons |
| Actuator limits | Accel, decel, top speed | Hard limits, enforced by both the plant and the QP |
| True vehicle | Sensor noise σ (position, heading, speed) | Measurement noise seen by the controller |
| Guidance | Cruise speed, max lateral accel, profile accel/decel, waypoint tolerance | Shape the speed profile and what counts as "achieved" |
| | Soft-limit violation | Slack penalty on soft limits: speed range, plus skid-steer track speeds |
| True vehicle | Mass, rolling resistance, drag area, traction μ, max drive power | Body physics; the controller assumes the same values |
| Terrain | Height scale, surface grip scale, *Terrain-aware prediction* | Scale the selected terrain and the surface grip; switch the controller's grade knowledge off |
| QP solver | Max ADMM iterations, tolerance | Trade accuracy against solve time |
| Simulation | Time scale | 0.1× to 5× real time |

Vehicle-specific:

| Vehicle | Knob | Effect |
|---|---|---|
| Ackermann | Model wheelbase | The controller's belief; set it different from the true wheelbase to study model mismatch |
| | Max steering angle / rate | Hard limits, enforced by both the plant and the QP |
| | True wheelbase, steering lag τ, drive lag τ | Unmodeled plant dynamics |
| Skid-steer | Model track width | The controller's belief, used in the track-speed limits |
| | Max track speed, max yaw rate | Hard limits, enforced by both the plant and the QP |
| | Max yaw acceleration | The MPC's turn-rate limit |
| | True track width, track drive lag τ, track acceleration limit | Unmodeled plant dynamics |
| | Turn efficiency | Fraction of the commanded yaw rate the tracks achieve (slip); below 1 is a model mismatch the MPC must reject |

Things to try:

- Raise *Steering lag τ* to 0.5 s: the vehicle starts to weave. Raise the *steering rate* weight, or lengthen the
  horizon, to recover.
- Set *Model wheelbase* 30% off the true value: it still tracks, with a small curvature bias.
- Drop *lateral* to 0.1: the vehicle cuts corners.
- Cut *Horizon steps* to 5: it overshoots on hairpins.
- Terrain `ridge`, heading mode east at 8 m/s: toggle *Terrain-aware prediction* and watch the speed chart.
- Terrain `steep_hill`: the planner brings the vehicle to a stop at the foot; the QP stays feasible throughout.
- Skid-steer: drop *Turn efficiency* to 0.6: turns lag at first, then feedback closes the gap.
- Skid-steer: in heading mode, set speed to 0 and pick a new heading: it pivots in place.
- Skid-steer: lower *Max track speed* toward the cruise speed: the MPC slows down in corners to free up the
  speed difference between the tracks that turning needs.
- Surface `ice`, Ackermann on the `slalom`: it understeers and slides wide of every gate (grip, not knowledge).
- Surface `ice_patches` over a scenario: watch the vehicle track cleanly, then drift as it crosses a blue patch.
- Surface `mud`: the skid-steer bogs down in rolling resistance and the planner crawls it through.
- A side slope (`incline`) with a low *Surface grip scale*: the vehicle crabs downhill holding a heading across it.

## Results (default tuning, headless)

Max / RMS cross-track error over a run of at least one full lap. Every waypoint was achieved within tolerance in
every run.

| Vehicle | Scenario | flat | rolling_hills | ridge | crater |
|---|---|---|---|---|---|
| Ackermann | s_curve | 0.30 / 0.12 m | 0.41 / 0.14 m | 0.31 / 0.12 m | 0.39 / 0.13 m |
| Ackermann | circuit | 0.10 / 0.05 m | 0.18 / 0.05 m | 0.14 / 0.06 m | 0.17 / 0.07 m |
| Ackermann | hairpins | 0.52 / 0.18 m | 0.92 / 0.31 m | 0.57 / 0.19 m | 0.52 / 0.20 m |
| Skid-steer | s_curve | 0.16 / 0.05 m | 0.16 / 0.05 m | 0.21 / 0.06 m | 0.16 / 0.05 m |
| Skid-steer | circuit | 0.04 / 0.02 m | 0.06 / 0.02 m | 0.05 / 0.02 m | 0.04 / 0.02 m |
| Skid-steer | hairpins | 0.24 / 0.06 m | 0.21 / 0.06 m | 0.24 / 0.06 m | 0.28 / 0.07 m |

- QP solves take 0.5–1.2 ms on average and at most about 3 ms, with no failures.
- The skid-steer cruises at 3.5 m/s against the Ackermann's 8–10 m/s, which explains most of the gap.
- A skid-steer pivot to 120° at 0 m/s involves no translation and settles in about 4 s.

## Modeling limitations

- **Point-mass friction, not contact physics.** Grip is a friction circle on a point mass: no tyre curves, slip
  ratios, suspension, load transfer or contact geometry. A vehicle cannot tip over, and there is no roll dynamics.
- **One friction coefficient.** No static-vs-kinetic distinction: a locked-wheel skid and threshold braking give the
  same stopping distance, so there is nothing for ABS to fight.
- **No longitudinal backslide.** A slope the brakes can grip holds the vehicle; a slope too steep to climb stops it,
  but it is held rather than sliding back down the fall-line (only *lateral* slip is modelled as a free velocity).
- **The controller does not anticipate low grip.** It carries a nominal μ and only reacts to slip through tracking
  error, so it enters a slick corner too fast and slides. Slowing down beforehand needs online grip estimation
  feeding a soft friction-circle constraint in the QP, a planned follow-up. (Grade *is* anticipated, from the
  local IMU-style gradient.)
- **Traction and power limits are not in the QP.** The planner respects them; the MPC only bounds the drive input.
  This is the same gap the friction-circle follow-up would close.
- **No odometry drift / `odom` frame** (see Coordinate frames). Appropriate below roughly 0.4 g lateral acceleration;
  for aggressive driving, swap in a dynamic bicycle model behind the same interface.
- **Forward driving only.** The QP enforces `v ≥ 0` and the plant cannot reverse.
- **Actuator lag is not in the prediction model.** It shows up as model mismatch. Augmenting the state with the turn
  input would capture it.
- **Skid-steer pivots overshoot.** A large pivot at zero speed overshoots by ~15° before settling, because the track
  lag is not modeled. Raising the turn-rate weight trades that overshoot for a slower turn.
- **No computation delay.** Solves are ~1 ms, so the command is applied in the same control period.

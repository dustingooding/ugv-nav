# Design and reconstruction guide

This document describes the structure, the key algorithms and the decisions of ugv-nav. It gives enough detail for
another engineer to rebuild the project. The [README](README.md) is the quickstart for users, and it links
the user guides in `docs/`. [Architecture](docs/architecture.md) shows the structure in C4 diagrams. This document is
the specification and its rationale. The decision log (§15) records the reasons for decisions that took several
attempts, so that nobody has to find them again.

## 1. Purpose and scope

ugv-nav is low-level trajectory-tracking control for **Ackermann** (car-like) and **skid-steer** (wheeled
differential-drive) vehicles. It drives a simulated plant to a commanded heading and speed, or along waypoints. The ground has
**terrain** (grade) and **variable surface friction** (wet, icy, muddy). A **browser visualizer** and a **headless**
mode show the results. The controller is linear time-varying MPC, solved as a dense QP in the inputs.

The simulated vehicles are real ones, each from its published specifications, with estimates marked as start values
for system identification. They live in `config/vehicles/` (§13):
- `f150`: a Ford F-150 SuperCrew 4x4 full-size pickup with an autonomy kit (Ackermann, 2.3 t, 3.69 m wheelbase).
- `warthog`: a Clearpath Warthog wheeled skid-steer UGV (320 kg with payload, 5 m/s); the plant reads the two wheels
  of each side as one contact patch.
- `x_maxx`: a Traxxas X-Maxx 8S, a 1/5-scale RC truck (§6), the deployment surrogate and the only vehicle that also
  drives behind an ArduRover autopilot.

The tire and speed-held contact model is quasi-static (a brush-model slip curve, §6). The controller uses it to learn the
grip from the slip of the wheels. These items are out of scope for now:

- transient tire dynamics
- tire loads that follow the suspension, and load transfer between the left and right wheels of an axle
- reverse driving that the operator or the planner asks for (the control side can do it, §4, also in guided mode)
- perception: no sensor finds obstacles or lethal ground.

§16 lists them as roadmap items.

## 2. Build and toolchain

- **Language and compiler:** C++23 with the system GCC 13. The code uses the `and`/`or` spellings, trailing return
  types, and concepts for polymorphism.
- **Build:** CMake and Ninja. The presets are `gcc-debug`, `gcc-release` and `gcc-asan` (Debug with
  `-fsanitize=address,undefined`). The binary directory is `out/build/<preset>`. Each preset fetches and builds its
  own dependencies in `out/build/<preset>/_deps`.
- **Toolchain source:** a Spack environment named `ugv-nav` (see `spack.yaml`, activated by `.envrc`). It supplies
  cmake, ninja and LLVM 19 (clang-tidy and clang-format). The compiler is the system g++. The neighboring
  `radix-relay` project uses the same arrangement. Use Spack for build tools, not uv or pip.
- **Dependencies (FetchContent):** Eigen 3.4, merit (the QP solver and the proven checker in Ada/SPARK, pinned to a
  commit; target `merit::merit`), nlohmann_json 3.11.3, cpp-httplib 0.18.3, for the tests only Catch2 3.7.1, OSQP 1.0.0
  (`osqpstatic`) and DAQP 0.12.1 (three files of its solver core, pinned to a commit; target `daqp::core`), and the
  MAVLink C library (`c_library_v2`, ardupilotmega dialect, header-only,
  pinned to a commit; target `mavlink::headers`).
- **Header order:** cpp-httplib includes `<resolv.h>`. Its `_res` macro breaks Eigen. A translation unit that uses
  both must include the Eigen-based headers **before** `httplib.h`.
- **Build discipline:** send build and test output to a temporary file and check the exit code. Read the file only on
  failure. Do not delete `out/`, because a rebuild takes a long time.
- **Formatting:** the repository has no `.clang-format` file. The style follows the `radix-relay` configuration with
  `PointerAlignment: Left` (`auto&`), 120 columns, and Allman braces for functions and classes. An editor linter can
  reformat a file on save.

## 3. Layered architecture

[Architecture](docs/architecture.md) has the diagrams: the system context, the containers, the components, the concepts,
the dynamic views, the libraries and the deployment. This section gives the text that goes with them.

There are four layers. Each one gives its result only to the next, apart from the reports that go back:

| Layer | Parts | Gives | Knows of the ground |
|---|---|---|---|
| Planner | `RoutePlanner`, `PlannerMap` | a route, through the approval gate | the planner map |
| Guidance | `GuidanceRunner`, `WaypointMission` | `ReferenceTrajectory`: the path and v(s) in `map` | the ground under its course, the zones, a local costmap |
| Controller | `MpcController`, drive interface | the command of the drive, held between control cycles | no map: the estimated slope and the learned grip and load |
| Vehicle | the plant and its sensors, simulated | the readings, from which a state estimator makes the `StateEstimate` | the true terrain and surface |

The frames follow the ROS conventions (REP-103 axes, REP-105 frame names).

Frames:

| Frame | Meaning | Used for |
|---|---|---|
| `wgs84` / `earth` | latitude/longitude on the WGS-84 ellipsoid (ECEF internally) | waypoint input, telemetry |
| `map` | ENU plane tangent to the ellipsoid at a datum: x east, y north [m], yaw CCW from east | planning, control, simulation |
| `base_link` | vehicle reference point (on the ground below the middle of the rear axle for the Ackermann, center for the skid-steer); x forward, y left, z up | vehicle state |

All numeric work occurs in `map`. `control::MapFrame` is the only translation between `map` and `wgs84`.

Vehicle geometry is a set of poses (`Eigen::Isometry3d`) in `base_link`, not loose distances: the center of mass with
its inertia tensor, the IMU mount, the axle and wheel contacts and the body outline (`chassis.hpp`). The outline is a polygon in
the x-y plane of `base_link`. The costmap uses it as the footprint. Lever arms, the wheelbase, the static weight
split and the height of the center of mass all come from these poses. A payload can later add a mass at its own pose.

### 3a. Closed-loop data flow

[Architecture §3b](docs/architecture.md#3b-the-control-runtime) shows the parts of the control runtime, and
[§5a](docs/architecture.md#5a-one-control-cycle) shows the order of one cycle.

These types cross between the layers:

- `ControlCycleInput` goes into the control runtime: the `StateEstimate` and the readings of the IMU, the turn, the wheel
  speed and the drive.
- `ReferenceTrajectory` goes from the guidance to the controller.
- `GroundEstimate` goes from the ground estimator to the guidance and to the controller.
- `ControllerOutput` goes from the controller to the drive interface, which gives the command of the drive.
- `PlanRequest`, `PlanResult`, `VerdictRequest` and `RouteVerdict` go between the route supervisor and the planner (§3d).

The controller sees only the reference, the estimate, the IMU reading, the ground estimate and its last command. The
true state of the plant goes only to the simulated sensors, the waypoint score and the reports. With the sensor set
`perfect`, the truth provider makes the estimate from it (§4).

### 3b. Libraries

[Architecture §6](docs/architecture.md#6-libraries) shows which library depends on which. The libraries, each with its
headers in `include/<namespace>/`:

- `src/control/` (`control::control`, namespace `control`): guidance and control. It runs on the vehicle, so it has
  no I/O and no plant.
- `src/assured/` (`assured::assured`, namespace `assured`): the proven parts, in Ada/SPARK, behind a C interface. It runs
  on the vehicle and depends on nothing. `control` uses its two gates (§6) and its safety decisions (§4).
  [Ada tools](docs/development.md#ada-tools) describes the build and the proof.
- `src/estimation/` (`estimation::estimation`, namespace `estimation`): the parts of the state estimator (§4a). It runs on
  the vehicle and depends on `control`, never the reverse.
- `src/config/` (`config::config`, namespace `config`): strict JSON documents for the control-side parameters (§13). It
  depends on `control`.
- `src/mavlink/` (`mavlink_link::link`, namespace `mavlink_link`): the MAVLink messages of guided mode, for the companion
  and for the simulated autopilot (§6). It depends on `control`.
- `src/simulation/` (`sim::simulation`, namespace `sim`): the simulated vehicles and the closed-loop harness. It
  depends on `control`, `estimation` and `mavlink_link`.
- `src/mujoco_simulation/` (`sim::mujoco`, namespace `sim`): rigid bodies on the MuJoCo physics engine, with the
  tires of this repo: the friction of MuJoCo reaches the full grip at a slip of about 1%, and the grip estimator learns
  from the gradual part of the traction curve. `MujocoAckermannPlant` is an Ackermann vehicle on four sprung wheels,
  with a solid rear axle if the vehicle states one. Its wheels touch the terrain itself, and only its body touches a grid
  of samples. It gives its own body motion (`HasBodyMotion`) to the sensors, and it can roll over (`CanRollOver`). The library depends on `sim::simulation` and
  MuJoCo. `--plant mujoco` selects it (§6).
- `src/planning/` (`planning::planning`, namespace `planning`): the route supervisor, the approval gate, and the planner
  with its map (§13). It runs on the vehicle and depends only on `control`.
- `src/app/` (`app::support` and `vehicle_sim`, namespace `app`): settings, knobs, telemetry, server, headless runner and
  missions. It runs on the development host only.
- `src/costmap/` (`costmap::costmap`, namespace `costmap`): the traversability map. It holds the ground properties
  fused by confidence and a layered costmap with the nav2 cost values. It has no vehicle physics and does not depend on
  `control`. The control library depends on it and builds the vehicle's cost layers.

The control library does not see the simulation headers. `guidance_tests` links only the control library, and the
CTest case "build: the control library has no simulation symbols" fails if the control library defines one.
`estimation_tests` and a CTest case of its own do the same for the estimation library, `config_tests` and a CTest case
for the configuration library, and `planning_tests` and a CTest case for the planning library. `planning_tests` also has a
vehicle with a `ControlRuntime`, a `RouteSupervisor` and a `RoutePlanner`, and with no simulator: it drives an approved
route around a zone.

### 3c. Concept seams

[Architecture §4](docs/architecture.md#4-code-the-concepts) shows the concepts and the types that satisfy them. §4 of this
document describes each one.

The app has one type for each vehicle with its drive and its plant (`app_settings.hpp`): `AckermannVehicle`,
`GuidedAckermannVehicle`, the same two on MuJoCo, and `SkidSteerVehicle`. Each one names its setup, its grip layout
(axles or sides), its controller, its ground estimator, its drive and its simulation. It also tells whether the vehicle
is speed-driven, which follows from the drive (`HoldsSpeed`). `AnySimulation` holds the five simulations in a
`std::variant`, and `std::visit` dispatches to them. The loader refuses a vehicle file that gives the grip layout of the
other type.

### 3d. Runtime (app / server / web)

[Architecture §3a](docs/architecture.md#3a-the-visualizer-process-and-its-threads) shows the process and its threads, and
[§5b](docs/architecture.md#5b-one-route-from-the-operator-to-the-vehicle) shows the way of a route through them.

**The thread boundary is the one of a vehicle.** The control side is the guidance, the MPC and the `RouteSupervisor`.
The planner is on the other side, with its map. Only messages cross. A `PlanRequest` holds all that the planner needs from
the vehicle for a route, and a `PlanResult` holds its answer, with the finished course for the vehicle: the control side
only swaps it in. A `VerdictRequest` and a `RouteVerdict` do the same for the
rest of a route. The ground readings and the position of the vehicle go to the planner once a second. The simulator is
only the plant and the sensors below the control side, so on a vehicle the boundary stays as it is.

Two interfaces keep the simulator and the settings files out of the planning library:

- **`ControlSide`** (concept): what the route supervisor needs of a vehicle. It reads the guidance, the measured state,
  the speed profile and the learned ground, and it gives a course or a waiting place. `ControlRuntime` satisfies it, so a
  vehicle needs no adapter. `ClosedLoopSimulation` satisfies it too.
- **`PlannerWorld`**: what the planner builds its map from. It has the ground as named sources, the speed profile and the
  outline of the vehicle, the zones and the map settings. A ground source is a function of the position, so map tiles can
  be one.

The settings do not cross as messages. The application makes the `PlannerWorld` from its settings (`planner_world`). It
gives the same terrain and surface presets to the planner map, and to the speed profile and the local costmap of the
guidance.

> A hard-real-time build replaces the server's mutex and the queue of the planner thread with a lock-free handoff. Then
> the control loop does not wait for the telemetry or for a message to be written.

## 4. Core abstractions (the spine of the design)

Five C++ concepts connect the pieces: `MotionModel`, `VehiclePlant`, `DriveInterface`, `TrackingController` and
`LearnsGround`. Dispatch occurs at compile time. To add a vehicle, write a model and a
plant. The QP code stays the same.

- **`MotionModel`** (`motion_model.hpp`) is the *prediction* model of the controller. It requires
  `derivative(state,input)`, `jacobians(state,input)` (continuous ∂/∂state and ∂/∂input), `turn_limits()`,
  `coupled_limits()`, `feedforward_turn(curvature,speed)`, `feedforward_acceleration(reference,desired)` and
  `fallback_turn(previous)`. Two free templates work for any model:
  - `step()` integrates with RK4.
  - `linearize()` gives A = I+dt·J_z and B = dt·J_u. It chooses the affine term c so that the linear model gives the
    same result as `step()` at the operating point.
- **`VehiclePlant`** (`vehicle_plant.hpp`) is the true simulated vehicle. It requires `step(command,dt)`,
  `reset(state)`, `displace(lateral,yaw)`, `state()` and `actuators()`. The command is what its drive takes. What a
  plant can have beyond that is a named concept each: `HasMountedImu`, `HasWheelSpeed`, `HasLateralSlip`,
  `HasAppliedDrive`, `HasSideDrives`, `HasTerrain`, `HasAxleContacts` and `HasAutopilot`. The simulation reads a
  capability only from a plant that has it, so each plant asserts its own at compile time. Whether a sensor gives a
  reading is a choice at run time.
- **`DriveInterface`** (`drive_interface.hpp`) turns the `ControllerOutput` into the command of the drive, at the
  control rate, on the controller side. `DirectDrive` passes the command as it is (Ackermann: drive torque and
  steering). `SideSpeedDrive` gives the speed loop of a skid-steer (§7). `GuidedDrive` gives the speed and yaw-rate
  setpoints of an autopilot in guided mode: the speed that the plan reaches at the end of its first step and the mean
  yaw rate of that step. The speed setpoint is never below zero along the travel, because an autopilot takes a negative
  speed as a command to drive backward. In reverse, the edge of the runtime gives it its negative sign. The autopilot closes its own loops on the throttle and the steering.
- **`TrackingController`** (`tracking_controller.hpp`) turns a `ControlRequest` into a `ControllerOutput`. It requires
  `compute(request)`, `reset()`, `horizon_steps()` and `step_dt()`. The request carries the time of the control cycle
  (`time`) and the state estimate (`StateEstimate`, `state_estimate.hpp`), with the time that it is for (`valid_at`).
  The difference is the age of the estimate. The controller does not use the two times yet: delay compensation will.
  It also carries the `GroundEstimate` that the controller plans with. The controller learns nothing itself.
- **`LearnsGround`** (`ground_estimator.hpp`) learns the ground under the vehicle. It requires
  `update(input, previous_command)`, `reset()`, `forget_last_cycle()` and `estimate()`.
  The `GroundEstimate` has the grip, the resistance
  beyond the model, the turn response, whether the tires slide, and what the cycle measured (`GroundReadings`).
  `GroundEstimator<Model>` (§7) is the estimator of the vehicles. `NoGroundEstimator` learns nothing: no grip, no
  resistance and a full turn response.
- **`ControlRuntime<Controller, Ground, Drive>`** (`control_runtime.hpp`) is the control side of one vehicle. It owns
  the guidance, the ground estimator, the ground recorder, the controller, the drive interface and the previous command.
  It has no I/O and no clock, so a vehicle and the simulation run the same code. The caller reads the sensors, calls
  `cycle(input)` at the control rate and sends the command.
  - The input (`ControlCycleInput`) has the time, the time since the last command, the `StateEstimate` and the readings
    of the sensors. The turn, the wheel speed, the drive and the IMU readings each carry their standard deviation and
    the time at which the sensor read them.
  - A step of the pose in `map` is a correction, not a movement: it changes `StateEstimate::odom_to_map`. `PoseSmoother` keeps the
    position that the vehicle steers by free of it: it gives the offset from the estimate back to where the vehicle was,
    and the offset runs out along a quintic within 0.5 m/s² (3.4 s for 1 m). The controller and the start of its
    reference use the smooth position. The progress, the zones, the lethal ground, the stops, the waypoint record, the
    ground recorder and the planner use the estimate. An offset larger than the recovery distance ends at once.
  - Each cycle does these steps in order: it gives the models of the ground estimator and the controller the local ground
    (§9), updates the ground estimator, records its readings for the planner's map (§8), updates the guidance, runs the
    controller, tells the guidance whether the command was usable, and runs the drive interface. The guidance and the
    controller plan with the same ground estimate, that of this cycle. `ControlRuntime::ground` reports it.
  - Before the first usable estimate, a cycle gives no command but the reason (`NoCommand`), and changes nothing. The
    caller decides what the drive does then. The simulation keeps the last command.
  - After it, each cycle gives a command. When the speed or the heading is invalid, or the time of the estimate stands
    still for 0.3 s, as it does without the IMU, the runtime engages the emergency stop (`state_lost`). The vehicle
    stops on a state that the runtime carries on from the last command, and then holds with the full brakes. The carried
    speed falls at least as fast as the stop plans, because on an upward slope the command also pushes. The vehicle uses
    the estimate again only after the release of the emergency stop. The ground estimator then forgets its last cycle
    (`forget_last_cycle`): the speed that changed in the gap would read as a load of 10 m/s². When only
    the position is invalid, the runtime carries on the position and the guidance stops in comfort (§8).
  - A position, heading or speed with a value that is not finite counts as invalid, and so do all three without a finite
    time. A position whose covariance is not finite is invalid too: nothing says how certain it is. When the clock of the
    runtime is not finite or goes back, the state is lost, because nothing can time the estimate.
  - `EstimateMonitor` (`control/estimate_monitor.hpp`) makes these decisions. It is one of the proven safety decisions.
- **Travel frame** (`travel_frame.hpp`): a vehicle that backs up is a vehicle that drives forward with its heading turned by
  180°. `ControlRuntime::set_travel_direction` changes the direction of a vehicle at rest. In reverse:
  - The edge of the runtime turns the estimate and the readings into the travel frame, and the command back to the body.
    What the runtime reports (`command`, `reference`, `last_output`) is on the body too. The guidance, the ground estimator,
    the controller and the drive see only speeds of zero or more, so the QP keeps `v ≥ 0`.
  - A speed, an acceleration and a pull of gravity along or across the body change their signs, and so does a steering
    angle. A yaw rate, the slope in `map`, the covariances and the learned grip stay. `turn_input` of a motion model tells
    which of the two its turn is.
  - The controller and the ground estimator use the `mirrored` vehicle: its center of mass, its axles or sides and its
    top speed. The front axle stays the one at the nose, with its steering and its share of the brakes. The guidance and the
    local map use the mirrored outline, tipping edges and speed profile (`max_reverse_speed`).
  - At a change of the direction, the controller starts its plan again from the command of the drive, and the learned road
    load starts from zero.
  - In forward travel, no value passes through these functions.
  - The heading of a heading command and the way along a route are directions of travel.
- **The safety decisions** are in Ada (`src/assured/`), and GNATprove proves their contracts for any input bits. Each is a
  function with no memory: the state before and the inputs give the next state. The C++ class around it keeps the state.
  - **`EstimateSwitch`** (`assured-estimate_switch.*`): the backup takes over exactly when the filter fails and the backup
    works. The filter takes over again exactly when it works and says that the vehicle stands, and the backup does not
    say that it moves. A switch never goes to an estimate that is not usable.
  - **`EstimateMonitor`** (`assured-estimate_monitor.*`): the control side uses an estimate only when its speed and its
    heading are usable numbers and its time moved forward within 0.3 s. After the first command, each cycle gives one.
    After a loss, the estimate counts again only from the release of the emergency stop. `is_position_lost` is here too
    (§8).
  - **`EmergencyStopLatch`** (`control/emergency_stop.hpp`, `assured-emergency_stop.*`): while the emergency stop is
    latched, the gear is Park, and only the release ends it (§8).
  - `assured-estimates.ads` states when an estimate is usable. A position that initializes is not. Only a later time
    makes an estimate new. After one time that was too far ahead by mistake, the producer in use counts as silent. The
    backup takes over, and the monitor engages the emergency stop. A producer that is not in use, and an estimate that
    the monitor lost, can restart their time: so the release of the emergency stop works, and the filter comes back at
    rest. The switch and the monitor share these rules, so a value that stops the vehicle also makes the filter fail,
    and the backup takes over first.
  - **What the proof does not cover:** an estimate that is wrong but has usable numbers and statuses. The C++ code that
    keeps the states, calls the steps in each cycle and brakes. The tools, as for the command gate (§6).
    `tests/safety_decisions_reference.cpp` has the same decisions in C++, and the tests compare the two on random
    sequences.
- **`StateEstimate`** is the state of the vehicle as the control side knows it: the pose and the speed with their
  covariance, a status for the position, the heading and the speed, the source of the position, and the ground slope
  (the gradient in the map frame, with its covariance) and its trend, when the producer gives them. A navigation filter,
  an adapter for the solution of another filter, or the simulation's truth fills it. A producer states what its source
  does not give as missing (an empty optional, or the status invalid), and never states a smaller covariance than its
  source has. In the simulation, the truth provider gives the measured state with the noise of the simulation as its
  covariance, and the true slope and trend under the true pose of the measurement (`ground_truth_slope.hpp`). The state
  estimator gives the slope and the trend from its sensors. Over MAVLink, the quality comes from the messages of the autopilot (§6), and the slope from its attitude (`slope_from_gravity`), with no trend.
- **`SensorSet`** (`sensor_spec.hpp`) describes the sensors of a vehicle as plain data: the IMU, the GNSS receiver
  with the errors of each kind of fix, the compass, the wheel speed and the steering. Each one has its timing (rate,
  latency, jitter, dropout), the error of each channel as a sum of parts (white noise, turn-on bias, bias random walk,
  Gauss-Markov error, scale factor, resolution), and, for the IMU and the receiver, its clock. The simulation uses it
  to simulate the sensors (`sensor_errors.hpp`), and a navigation filter can use it to model them. The mounts are in
  the chassis (`imu`, `gnss_antenna`). The presets are in `config/sensor_sets/` (`sensor_set`, `--sensors`). `perfect`
  states `ground_truth`: the truth provider gives the estimate. It also states `senses_ground`, for the local map.
- **The state estimator** (`estimation::StateEstimator`, §4a) gives the estimate and the IMU reading in direct drive
  with a sensor set that has an IMU, a GNSS receiver and a compass, as each preset but `perfect` has. The harness passes
  it the readings as they arrive, the slide flag of the last cycle, and whether the applied command holds the vehicle.
  The vehicle stands still only while its command holds it: at a constant crawl of 0.1 m/s the IMU reads as at rest, the
  speed is within the noise of a fix, and a sensorless motor controller cannot read it. The estimator starts on a
  vehicle at rest, after about 1.5 s. The controller gives no command before that, so the brakes hold an Ackermann
  vehicle and the sides of a skid-steer hold zero speed. `SlopeEstimator` gives the slope and the trend (§4a). In a
  GNSS outage the wheel speed carries the speed of the estimate, and `wheels_aid` in the estimate says so. The filter
  gets no wheel speed in a slide and for 3 s after one. After 1 s without a fix the status of the position is
  `dead_reckoning`, and so is the status of the speed unless the wheels carry it.
- **A silent sensor** (`sim::VehicleSensor`, `SimulationConfig::silent_sensors`, `set_silent_sensors`) gives no
  readings, as with its cable pulled. It stays in the sensor set, so the estimator keeps running and the vehicle drives
  on with the other sensors. A change of the sensor set starts the estimator again instead. `has_sensor` says which
  sensors the vehicle has with its set and its drive: `perfect` has no GNSS receiver and no compass, and in guided mode
  the autopilot has its own sensors, so none can be silent. With the IMU silent the estimate stays at its last value
  and its age grows, and the vehicle stops by the emergency stop.
- **`EstimateSwitch`** (`control/estimate_switch.hpp`) gives the control side one estimate from two producers: the
  `StateEstimator` drives, and the filter of the autopilot (EKF3) runs beside it as its backup.
  - The estimator fails when it gives no newer estimate for 0.1 s (`silence`, shorter than the 0.3 s after which the
    runtime stops the vehicle), or no usable position, heading or speed. A value that is not finite is not usable,
    whatever its status says. The backup then takes over, if its position, heading and speed are aligned. A GNSS outage
    makes no switch: the estimator carries the position on, and the backup is not aligned. When both fail, the vehicle
    stops as it does without a backup.
  - The backup stays in use until the vehicle stands and the estimator works again. A backup that is silent or has no
    usable speed does not have to say that the vehicle stands: its last speed would keep the estimator out for good. An
    estimator that starts again needs a vehicle at rest anyway.
  - `odom` goes on through a switch. The pose in it moves on from the last estimate, and the difference between the two
    producers changes `odom_to_map`. So the pose smoother spreads it, heading included, and the ground on the local map
    stays beside the vehicle.
  - In a direct drive the simulation has no autopilot. `sim::AutopilotFilter` stands in for its filter: the true state
    with errors of its own that wander, sized by the receiver and the compass of the sensor set, at 50 Hz and 20 ms
    late. The IMU reading and the slope then come from the tilt filter. In guided mode the estimate comes from the
    autopilot anyway, and there is no switch.
  - `VehicleSensor::navigation_filter` silences the estimator, as when its program stops.
- **`LatestValueAdapter`** (`latest_value_adapter.hpp`) is the plainest producer of the estimate, with no filter. It
  keeps the newest GNSS fix by its stamp. It takes the fix to base_link with the heading, and gives the speed as the
  velocity along the heading, less the turn over the lever arm of the antenna. The covariance has the position, the
  heading over the lever arm, and the speed. The estimate is for the time of the fix (`valid_at`), and the adapter does
  not predict it forward. In direct drive with a sensor set that has no IMU or no compass, the simulation's GNSS
  receiver (`gnss_receiver.hpp`) feeds it. Its antenna leans with the body, and the adapter does not correct the lean.
  The heading is the measured yaw, and the controller waits for the first fix.
- **The controller compares readings of one time.** The estimate can be older than the wheel speed by the sensing
  delay of its source. The controller keeps one second of wheel speed (`ReadingHistory`, `reading_history.hpp`), and
  the slip, spin and rest checks use the wheel speed at the estimate's `valid_at`. Before the oldest kept reading there
  is no slip reading.
  The slip filter counts the reading of one estimate once: while the estimate is no newer than the one of the last
  reading (a lost fix, or a control rate above the fix rate), the reading is a repeat (`TireSlip::repeat`) and the
  filter keeps its state.
- **Raw IMU** (`raw_imu.hpp`, `imu_unit.hpp`). With a sensor set that is not `perfect`, in
  direct drive, the simulation's IMU unit (`imu_unit.hpp`) reads the specific force and the angular rate in its own
  axes, averaged between its samples, with the errors of the preset. They come from the true motion of the body
  (`body_motion.hpp`): its pose on the ground, with the tilt on its suspension (`body_attitude.hpp`,
  `Chassis::suspension`: pitch and roll gradients and a second-order response; the plant's tire loads do not use it).
  Over a crest and into a dip, the unit thus reads the turn of the ground and the force of its curve. As the body sways
  on its suspension, the unit moves over its lever arm. `LeverArmFilter` turns each reading into the axes of base_link
  and removes the lever arm, with the angular acceleration about all three axes. That acceleration comes from the gyro
  through a low-pass filter (0.03 s), and the specific force goes through the same filter, so the sway leaves both at
  the same time. The state estimator and `RawImuAdapter` use it.
- **`RawImuAdapter`** (`raw_imu.hpp`, `tilt_filter.hpp`, `wheel_speed_motion.hpp`) gives the IMU reading of base_link to
  a sensor set with an IMU and without a receiver or a compass, for which there is no filter. It removes gravity with
  the `TiltFilter`: the gyro turns gravity each sample, and the accelerometer pulls it with a time constant of 3 s
  toward the acceleration from the wheel speed minus the specific force. `WheelSpeedMotion` gives that acceleration
  (along: the change of the wheel speed; across: the wheel speed times the gyro) only while the wheel speed and the
  estimate's speed agree at the estimate's time, and the newest wheel speed is no older than `max_age` (0.25 s) then;
  while the wheels spin, lock or slide, and below the floor of a sensorless motor controller, the gyro alone carries the
  tilt. The tilt cannot tell the slope of the ground from the pitch and roll of the body, so the gravity terms include
  the body's tilt.
- **Compass, motor-speed wheel speed and steering sensor** (`scalar_sensor.hpp`). With a sensor set that is not
  `perfect`, in direct drive, each is a `ScalarSensor`: the errors of its channel through its timing, dated at its
  arrival less the nominal latency, stating the steady deviation of its errors. The compass gives the heading to the
  state estimator, or to the latest-value adapter; the field of the motor current turns it by `drive_coupling` at full
  drive, with the sign of the drive (none at rest, where the brakes hold), and the reading states that coupling as well.
  The wheel speed is the motor speed (`motor_wheel_speed`): the tire's growth makes it read low at speed. Its reading
  states that growth and the error of the rolling radius as `Reading::scale_deviation`, the part of the error that does
  not average out. Below the `min_speed` of a sensorless motor controller it reads zero, which the vehicle interface
  passes as no reading. The turn is the steering sensor's reading; without one there is no turn, as over MAVLink. The
  understeer check and the demanded yaw rate take the turn that the steering surely demands: the model discount less
  `grip.noise_deviations` standard deviations of the turn reading and of the gyro; with none surely demanded, there is
  no understeer.
- **Scripted GNSS faults** (`GnssFault`, `GnssReceiver::add_fault`): from a start to an end, the receiver's fixes jump
  by an offset, stop, or are of another kind with its errors. The `gnss_fault` step of an operator mission starts one
  (`ClosedLoopSimulation::add_gnss_fault`); without a receiver the step is not met.

`MpcController<Model>` has one definition. The library instantiates it explicitly for `AckermannModel`,
`SkidSteerModel` and their `TerrainAwareModel<…>` wrappers. `GroundEstimator<Model>` has the same instances.
`ClosedLoopSimulation<Plant, Controller, Ground, Drive, Link>` composes any plant with the control runtime of any
controller, ground estimator and drive interface, over a direct link or MAVLink.

### 4a. The state estimator

`estimation::StateEstimator` joins these parts. It takes the readings of the sensors as they arrive, starts the filter
after one second of standstill, and tells the filter when the vehicle stands still and when its wheels roll. A vehicle that creeps while its brakes just
carry a slope reads as at rest on the IMU, so the mean velocity of the fixes of the last second must show no speed too. It also gives
the IMU reading of base_link, less the biases of the filter, with gravity from the attitude of the filter.

**Clocks.** `ClockMapping` gives the local time of the stamps of each sensor's own clock.

**Start.** `start_at_rest` gives the start of the filter from the mean acceleration, a fix and a compass reading.

**Filter.** `NavigationFilter` is an error-state Kalman filter that the IMU predicts.

- These readings correct it: the GNSS position and velocity of the antenna, and the readings of `vehicle_readings` (a
  compass, a vehicle that stands still, wheels that roll without a side slip, and the wheel speed).
- Its error has 22 parts: the position, the velocity, the attitude, the gyro and accelerometer biases, the correlated
  error of the GNSS position, the bias of the compass, the scale and the slip of the wheels, and the scale of
  the gyro in a turn.
- While fixes come, the wheel speed corrects only the scale and the slip of the wheels. After 1 s without a fix it corrects
  the motion too, unless it is more than three standard deviations (`wheel_gate_deviations`) from the estimate.
- `NavigationFilterTuning` holds the gates and the noise that the sensors do not state. It is the `filter` part of the
  `state_estimator` section of a vehicle file. The `backup_switch` part is for the `EstimateSwitch`.
- The heading is `initializing` while its standard deviation is above 0.1 rad, and `invalid` above 0.5 rad. The speed is
  `invalid` above 1 m/s.
- Over a gap in the IMU readings of more than 0.1 s, the filter adds to its covariance how the vehicle can move in that
  time.

**Wrong fixes.** A fix whose position is five standard deviations or more from the estimate corrects only the velocity. When
such fixes agree with each other for 3 s, the estimate is what is wrong, and the position starts again at the fix. After a
time with no fix, or for a better kind of fix, 0.3 s is enough.

**Late readings.** `ReplayingFilter` uses each reading at its own time. It keeps the filter after each reading of the last
0.5 s, puts a late reading in at its time, and does the later readings again. It drops and counts a reading older than that.

**Slope.** `SlopeEstimator` gives the slope of the ground from two readings with their joint covariance.

- The attitude of the body, less the deflection of its suspension (`Chassis::suspension` times the acceleration, with a
  first-order lag), shows the slope along and across.
- The velocity of base_link shows it in the direction of the movement, with no part from the suspension, but only at speed.
- The deviation includes 30% of the deflection for what the suspension model misses, and all of the change that the lag
  still has to follow.
- The slope trend is the turn of the ground from the gyro over the speed along the nose, less the turn of the deflection.
  It is per meter along the heading, so it is the same in the travel frame. Its deviation
  includes that turn.

## 5. State and models

Both vehicle types share one state type and one input type (`vehicle_state.hpp`). The state is `z = [x, y, ψ, v]` (4) and
the input is `u = [a, turn]` (2). Each vehicle gives its own meaning to `turn`. `state_size` and `input_size` are
compile-time constants, so the blocks of each step are fixed-size Eigen.

| | Ackermann | Skid-steer |
|---|---|---|
| turn input | steering angle δ | yaw rate ω |
| yaw dynamics | `ψ̇ = v·tanδ / L` | `ψ̇ = ω` |
| turn limits | `|δ|≤δ_max`, `|Δδ|≤δ̇_max·dt` | `|ω|≤ω_max`, `|Δω|≤ω̇_max·dt` |
| coupled limits | none | each side `|v ± ωB/2| ≤ v_side` (soft) |
| curvature feedforward | `δ_ff = atan(Lκ)` | `ω_ff = vκ` |
| pivot at v=0 | no | yes |
| solver-failure fallback | hold steering | ω = 0 |

Both share `ẋ = v cosψ`, `ẏ = v sinψ` and `v̇ = a`. The `feedforward_acceleration` of a planar kinematic model returns
the desired acceleration unchanged, because the model has no road load. The terrain wrapper (§6) overrides it.

## 6. Physics (plant and prediction)

The main principle: **grip limits the vehicle only when something demands force.** The model treats the two
consequences separately.

**Height field** (`terrain.hpp`): `h(x,y)` is a constant grade plus a sum of Gaussian hills and hollows and of
escarpments. An escarpment is a straight cliff edge, raised on its left. Across the edge, the height changes over the
wall width with a smoothstep, so the wall is steepest (1.5 · height / wall) at the edge line. Past each end, a ramp
takes the raised side back to the base. The `cliffs` terrain has a 4 m cliff south of the courses. It provides:

- `height`
- `gradient` (∇h)
- `slope_along(x,y,yaw)` = ∇h·heading (rise over run along the direction of travel)
- `in_plane_gravity`: the horizontal pull of gravity in the map plane. Its magnitude is `g·sinθ` (θ = atan|∇h|), and
  it points downhill.

The gradients are analytic, so the plant and the MPC linearization can both use them.

**Point-mass longitudinal body** (`vehicle_body.hpp`): `road_load(body, speed, slope)` is the sum of gravity along the
slope, rolling resistance and aero drag, per unit mass. A `tanh` ramp brings in the rolling resistance near rest.
`drive_limits` gives the traction and power caps: `{max_drive = min(μ·g·cosθ, P/(m·v)), max_brake = μ·g·cosθ}`.

**Surface friction field** (`surface.hpp`): `SurfaceField` is a base condition plus Gaussian patches, and strips
over them (a line with a uniform width and a Gaussian edge, as a stream). Each patch or strip gives a `grip` multiplier
on μ and a `drag` multiplier on rolling resistance. `with_surface(body, condition)` returns the body as it behaves
locally (`μ·grip`, `C_rr·drag`). The surface field and the height field are independent:

- flat ground can be slick
- mud is sticky (high drag) and slippery (low grip).

The surface is ground truth in the plant. The ground estimator learns it (§7).

**Surface contact** (`surface_contact.hpp`): `contact_frame` gives the surface normal and the heading in the
surface. Both plants are rigid bodies on `step_wheeled_body` (below), and its tests are the tests of the tire curves.
Gravity, the normal reaction, rolling resistance (proportional to the normal load), drag and the tire force act as vectors. The grip is
`μ·N`, so it decreases with `cos θ` on a slope.

- **Brush-model slip curve** (`TractionCurve`, `tire.hpp`): a tire passes force only when it slips.
  - At a light force the slip is proportional to the force. The stiffness `C` (force per unit normal load per unit
    slip) is the same on all ground.
  - As the force approaches the grip, the curve bends over. It peaks at a slip of `3μ/C`, so the peak comes sooner on
    slick ground.
  - The used fraction `u = F/μN` and the slip relative to the peak `s` follow `u = 1 − (1 − s)³`.
  - Past the peak, the force decreases toward the sliding fraction of the grip.
  - Slips along and across the heading combine as fractions of their peaks.
- **Gripping:** the grip holds two forces together: the force that stops all slip across the heading, and the drive.
  While it holds them, the mass follows its heading. The wheels then run ahead of the ground (behind it when braking)
  by exactly the slip that the drive needs. The slip ratio uses the faster of the wheel speed and the ground speed, as
  the tire convention defines it.
- **Sliding:** past the grip, the force comes from the slip along and across the heading. The wheels on a body that
  slides sideways balance their torque. They pass the drive that the controller asks for, at the slip that it takes.
  Torque-driven wheels spin or lock only when the drive is more than the slide can pass. The rotating mass of the
  wheels sets how fast they spin or lock.
- **Sides** are speed-controlled. The drive takes a `SideDriveCommand` (speed, ramp rate, yaw rate). Each side runs
  at the speed that the drive asks for, and the ground force comes from the slip between the side and the ground.
  Sides keep their grip to a higher slip, and they lose little of it when they slide.
  - The motor of each side has a force limit (`max_side_force`) and a power limit. The motors share the power: each
    has at least half of it, and all that the other motor does not use. A motor that cannot apply the force that
    holds its side speed applies its limit, and the side runs at the slip of that force (`WheelInput::motor`).
  - The drive has no limit on the slip. On ground that cannot take the force, a side spins as fast as its target.
- **Steering** turns the body only as fast as the cornering force can turn its velocity. The cornering force is the
  grip that remains after the drive. The pull of a side slope adds to that force:
  - when the vehicle turns down the slope, the tires carry more turn than their grip alone
  - when it turns up the slope, they carry less.

  Past that limit the vehicle understeers.
- **Driver aids:** the plants model neither traction control nor ABS, so the controller manages spin and lockup itself.
  The brakes and the drive hold the mass on any slope that they can grip. The mass never rolls against its gear.

**Rigid body on wheels or speed-held contacts** (`wheeled_body.hpp`, `step_wheeled_body`; both plants): a rigid body in the tangent
plane of the surface, with a yaw rate of its own. The Ackermann plant has one lumped wheel for each axle. The
skid-steer plant has two contacts for each side, at the middles of the front and rear halves of its ground patch.

- **Grip as a constraint:** a gripping wheel leaves its contact no velocity across the wheel heading at the end of the
  step. One linear solve gives the lateral forces of all gripping wheels together, through the mass and the yaw
  inertia. The heading at the end of the step turns with the new yaw rate. A short fixed-point iteration on that turn
  makes the constraint exact. With all wheels gripping, the yaw rate is the kinematic `v·tanδ/L`.
- **Slide:** the wheel furthest past its friction circle (μ times its load) slides with the brush-model sliding force.
  The solve runs again for the others. A sliding front axle turns the body less than the steering asks
  (understeer). A sliding rear axle (locked, spinning, or past its cornering grip) lets it turn more (oversteer).
- **Axle loads** (`chassis.hpp`, `axle_loads`): the static split by the position of the center of mass, plus the load
  transfer from the ground forces of the last step at the height of the center of mass. Drive and climbs move load
  to the rear axle; braking moves it to the front axle.
- **Drivetrain** (`drivetrain.hpp`, `split_drive`): front, rear or all-wheel drive. The center differential is open
  (half each), limited-slip (up to the torque bias ratio) or locked (by load, with the torque an axle cannot pass sent
  to the other). The default is all-wheel drive with a locked center differential. The brakes split by
  `front_brake_share` (0.6), whatever the drivetrain.
- **Ground under each axle:** each axle samples the surface field at its own contact, so one axle can be on ice and the
  other on dry ground.
- **Held at rest:** where `base_link` would roll against the gear, the brakes or the drive hold it. With all wheels gripping,
  nothing else can move, so the body is at rest. The anti-windup at rest applies to the drive only: a brake request
  stays applied, so the brakes hold a vehicle on a descent.
- **Brakes at rest** (`hold_with_brake`): a braked wheel at rest is a speed-held contact at speed 0. The brake
  is its motor, with the brake force as the limit both ways. The brake thus applies only the force that holds the
  wheel. On level ground the tire force is zero. Where the hold needs more than the brake force, the wheel gets the
  full brake force, as a motor at its limit. A wheel is at rest when it does not slip and has no wheel speed. Its
  ground speed must also be one that the brake stops in one step. A fixed brake force at rest pushes a steered wheel
  sideways. The rear axle then slides and grips in turn, and the tire force cycles at standstill.
- **Direction of travel** (`TravelLimits`): in forward gear, `base_link` and the torque-driven wheels move from rest to
  `max_speed`. In reverse gear they move from rest to `max_reverse_speed` backward. Drive pushes the way of the gear,
  and the brakes push against it. A body in reverse moves as a body with its axles, its center of mass and its IMU
  turned by 180° moves forward. A test compares the two while they drive, coast, slide, brake, lock and hold.
- Left and right are one lumped wheel per axle, so an open and a locked axle differential act the same. Per-wheel
  contacts come later (§16).
- **Speed-held contacts** (`WheelInput::held_speed`): a motor holds the contact at the held speed, so its drive is a
  constraint too. The skid-steer sides are speed-held contacts. A gripping contact moves at the held speed less the
  slip that its drive needs, and across its heading at the slip angle that its lateral force needs. Both slips are
  fractions of the held or ground speed, because the ground under the contact shears in proportion to the distance
  that the contact moves over it. Thus a contact at rest grips with no slip, and a skid-steer parked on a side slope
  stays put. Newton steps on the brush curves find the slips. A step past the grip falls back inside it. A contact
  that needs more than its peak slip to reach its speed slides.
- **Scrub:** a turn needs the ends of each side patch to move sideways. At speed they move at their slip angle. At
  rest or in a tight turn they slide. Nothing in the model sets a turn efficiency: the sides slip along their length
  until their drive balances the scrub. In a pivot on firm ground the body yaws at about
  `1 / (1 + (C_across / C_along) · (L / 2w)²)` of the side rate (3/4 for the default sides, patch length `L` =
  track width `w`). A gripping side also resists a small turn at rest until the drive breaks the patch ends loose.
- **Side loads** (`chassis.hpp`, `side_loads`): the static split by the position of the center of mass, plus the
  load transfer from the ground forces of the last step: a force to the left moves load to the right side, and a
  forward force moves load to the rear halves. A side or a half on a side slope downhill carries more.
- **Ground under each contact:** a strip of ice under one side leaves only the other side to drive. The vehicle then
  accelerates only as hard as that side can push, and it turns toward the ice once that side nears its grip.

**Plant sensors** (what a real vehicle reports over CAN):

- an IMU: longitudinal and lateral acceleration, yaw rate, the gravity component across the slope, and the gravity
  component that pushes the vehicle onto the ground. The reading is at the level of a navigation filter: gravity is out
  of the acceleration, and the gravity components come from the attitude. The Ackermann plant reports the acceleration
  of the mount point (`Chassis::imu`: for the F-150, 1.9 m ahead of the rear axle and 0.9 m above the ground) and the
  angular rate, in the axes of the IMU (`MountedImuReading`, `imu_mount.hpp`). The measurement path takes the reading
  to `base_link` (§11). The IMU of the Warthog is at (0.2, 0, 0.85) m from the middle of its side patches.
- the wheel or side speed. For the Ackermann, the mean of the driven axles, with the steered wheels taken along the
  body (`speed·cos δ`): without slip it is the speed of `base_link`. The raw front wheels roll faster than the rear in
  a turn, and the grip estimator would read that as slip.
- the steering position
- the drive that the motors apply (a torque sensor). A skid-steer with a motor for each side also reads the
  drive of each side (`DriveMeasurement::sides`).

**`TerrainAwareModel<Kinematics>`** (`terrain_aware_model.hpp`) wraps a kinematic model with a terrain and a body. It
satisfies `MotionModel` itself, so `MpcController<TerrainAwareModel<…>>` predicts grade with the same QP. It does these
things:

- It subtracts the road load from the acceleration derivative.
- It scales the map-frame velocity by cosθ (surface speed to horizontal speed).
- It adjusts the Jacobians: the kinematic part analytically, the terrain factors by central differences.
- Its `feedforward_acceleration` adds the road load back. The controller thus *plans* a climb in advance.

A `GradeTrend` lets it predict a change of slope ahead (§9). The trend is the change of the grade along the heading per
meter, and the distance over which that rate holds.

The plants wrap `step_wheeled_body` with their actuators (`ackermann_plant.*`, `skid_steer_plant.*`):

- actuator lag and power limits
- steering-rate limits (Ackermann)
- lagged side drives (skid-steer). The drive mixes the yaw rate command into side speeds with the track width times
  `track_width_multiplier` (1.2 for the Warthog), as the wheel separation multiplier of a ROS `diff_drive_controller`
  does. The calibration makes the body yaw at about the commanded rate on firm ground. On ice the body still yaws
  slower, so the controller sees the understeer.

**Reverse gear** (`drive_command.hpp`, `travel_limits.hpp`): a `DriveCommand` has the gear beside the acceleration and the
steering. The acceleration is along the travel: positive for the motor, negative for the brakes. All readings of the
plant (speed, wheel speed, applied drive, IMU) stay in the body frame, so a vehicle that backs up has a negative speed.

- The plant takes the other gear only when the vehicle stands or already moves that way (`gear_after_request`). Until
  then the motor gives no drive, and the brakes work.
- `front_brake_share` stays with the real front axle. In reverse, braking moves load to the rear axle, so the front wheels
  lock first.
- The skid-steer has no gear lever. A speed setpoint below zero drives it backward, and a setpoint of zero keeps the
  direction.
- The vehicle on MuJoCo takes the same command. Its body can still roll either way.
- The top speed is that of `base_link`. A wheel on a wider circle, as a steered front wheel, rolls faster than it.
- The autopilot plant takes the gear from the sign of its speed target. With no speed as the target, the gear stays.

The **autopilot plant** (`autopilot_plant.*`) puts an Ackermann plant, of this repo or on MuJoCo, behind an ArduRover
autopilot in guided mode. `Autopilot` holds the loops, and `AutopilotPlant<Vehicle>` connects them to the vehicle. It takes
the speed and yaw-rate setpoints of `GuidedDrive`. Every 20 ms it runs the loops of ArduRover's `AR_AttitudeControl`:

- Speed: the target moves toward the command within `ATC_ACCEL_MAX` and `ATC_DECEL_MAX`. The throttle is the cruise
  feedforward (target × `CRUISE_THROTTLE` / `CRUISE_SPEED`) plus a PI on the filtered speed error. Full throttle is
  the largest drive, and full negative throttle the largest braking.
- Yaw rate: the target moves within `ATC_STR_ACC_MAX`, and stays within `ATC_STR_RAT_MAX` and the lateral acceleration
  of `ATC_TURN_MAX_G`. The steering is FF × target plus a PI on the filtered yaw-rate error. Full steering is full lock.
- In reverse, the speed target and the throttle are negative: a negative throttle drives, and a positive one brakes. The
  steering output changes its sign while the ground speed is negative, as in `AP_MotorsUGV::output_regular`, but only in
  reverse gear: ArduRover does it at any negative speed, also at rest before a start forward (§16). The sign follows the speed, so at the start the wheels first turn to the wrong side, until the vehicle moves.
- With `stop_speed` (`ATC_STOP_SPEED`), a vehicle that stands with no speed as its target gets a neutral throttle, and the
  speed loop starts again. ArduRover has 0.1 m/s. The default here is zero, which turns it off.
- `brakes_before_reverse` is for a motor controller with the setting "forward, brake, reverse", as hobby ones have: a
  negative throttle only brakes until a brake and then a neutral throttle came. ArduRover does not know of it. Without a
  brake before the stop, the vehicle then stands with a growing brake. It is off by default: ArduPilot advises the setting
  "forward and reverse" for a rover.
- The autopilot measures the ground speed and the yaw rate itself. The I term does not grow while its output is at
  the limit.

`AutopilotParams` holds ArduRover's defaults. `tuned_autopilot` sets what an owner tunes for the vehicle:

- the cruise throttle against the road load at cruise speed, and the acceleration limits of the drive;
- the steering feedforward of a kinematic turn at cruise speed;
- the speed loop: the throttle gives an acceleration, so the speed integrates it. P puts the crossover at half the
  bandwidth of the drive lag (P·A = 1/(2τa): 1.04 for the X-Maxx), and I has its zero at a quarter of the crossover
  (1.56 rad/s for the X-Maxx);
- the yaw-rate loop: the steering gives a yaw rate in proportion, K(v) = v·δmax/L. The PI zero cancels the steering
  lag (P = I·τs), and the crossover is at half its bandwidth at half the cruise speed (I = 3.33, P = 0.27 for the
  X-Maxx). Below that
  speed the loop is slower in proportion: a yaw-rate setpoint asks for little at a crawl. The loop of the plant has no
  speed scaling. ArduRover 4.7.3 has one that the plant leaves out: above `MOT_SPD_SCA_BASE` (1 m/s) it divides the
  steering output by the speed, and below it the I term does not grow (§16).

The PID internals follow AC_PID as far as the public source shows. All values are start values for system
identification. The X-Maxx is the only vehicle behind an autopilot; the F-150 and the Warthog drive directly.

`GuidedDrive` leads the plan: the speed setpoint is the planned speed one time constant of the speed loop ahead
(1/(P·A), 0.5 s), so that the P term gives the planned acceleration; the yaw-rate setpoint is the planned yaw rate one
steering lag ahead. With the setpoint one plan step ahead, the speed error that the autopilot sees is at most
a·0.1 s, and it brakes for a bend with about a fifth of the planned deceleration. Both the leads and the tuned gains
are needed: with either one alone, slalom and hairpins on flat dry ground fail.

The speed loop of the autopilot applies the drive, so a vehicle behind it is speed-driven
(`GroundEstimatorConfig::speed_driven`), and the ground estimator predicts with the drive that the sensor reads. Without
it, the disturbance estimator learns the gap between its own acceleration command and the drive as a load, and the plan
crawls: 1 of 6 waypoints of the S-curve in 60 s. With it, the S-curve of the closed-loop test completes. On the flat dry
scenarios the largest lateral error behind the tuned autopilot is 0.07 to 1.8 m, against 0.12 to 1.4 m with direct
drive; the largest speed error is about 1.5 m/s, against 0.2 to 0.8 m/s.

**Command gate** (`command_gate.*`, `src/assured/assured-command_gate.*`): the last step before the encoder of the
setpoint. It guards the speed and the yaw rate with a contract that GNATprove proves for any input bits. The sender calls
it each control cycle, also without a new command, with the newest command, the time of that command and the time now.
The simulation has the gate by default in guided mode (`set_command_gate`).

- **Ranges.** The speed stays from zero to `cruise_speed`, in reverse from zero to `max_reverse_speed` backward, and the yaw
  rate within the `ATC_STR_RAT_MAX` of the autopilot. A finite command outside becomes the nearest within.
- **Direction.** The speed changes its sign only through a command of no speed, which is proven. The class around the step
  lets only speeds of the direction of travel pass (`set_travel_direction`). In forward travel, no speed below zero passes.
- **Change of the yaw rate.** At most `most_yaw_acceleration` (15 rad/s²) times the time since the last step. Each bound is
  the sum of two doubles, so it has the rounding error of that sum. The speed has no rate limit, so an urgent stop of the
  guidance passes at once. The first command has no such limit, because there is no command before it.
- **Unchanged.** A valid command within all limits passes unchanged.
- **Stop.** A command that is not finite, is older than `command_timeout` (0.3 s) or is from the future starts the stop. So
  does a clock that does not move forward. The speed falls toward zero from the last commanded speed with the `max_deceleration` of the
  speed profile, as in Park. A valid command that is slower counts, so the guidance can brake harder. The yaw rate falls
  with the speed, so the curvature stays. The gate does not use the measured speed.
- **Release.** The stop is latched, and the gear goes to Park. The gate drives on only after an explicit Drive, when it
  commands no speed and the command is valid.
- **Limits or a state that are not usable** give no speed and no yaw rate at once, latched. The configuration refuses such
  limits at the start.

The step is a function with no memory: the state before, the command and the limits give the next state. The step in Ada
gets its numbers as raw bits. There is no second version on the vehicle: `tests/command_gate_reference.cpp` is the same in
C++, for the comparison in the tests only. Both are compiled with `-ffp-contract=off`, so that each operation rounds as SPARK assumes.

**What the proof does not cover:**

- Whether a command is right for the place. The gate has no map, no path and no grip, and it cannot see that a command
  within the limits is wrong. Its stop does not brake harder near a zone, and on ice it can ask for more than the grip.
- The vehicle. The proof is about the setpoint. The autopilot follows it with a lag: a truck that speeds up can go on
  for about 0.2 s. When commands fail during an urgent stop, the gate goes on at the comfortable deceleration.
- Its own process. When the sender stops, only the `GUID_TIMEOUT` of the autopilot is left. A clock that is wrong but moves
  forward makes the age wrong.
- The code around it: the C++ wrapper and class, which keep the state, make the limits and time the calls; and the encoder,
  which rounds to 32 bits after the gate. Tests cover these.
- The tools: GNAT, `'Valid`, the provers, and that the raw bits give the right number. Tests compare the step with the
  reference on random sequences and on random bits.
- The time that the step takes.

**Direct gate** (`direct_gate.*`, `src/assured/assured-direct_gate.*`): the last step before the actuators of the F-150
and the X-Maxx in direct drive. It guards the acceleration and the steering angle, with a contract that GNATprove proves for
any input bits. No speed loop is below it, so it makes the stop itself. The simulation has it by default in direct drive
(`set_command_gate`). The Warthog has no gate yet: its command is the speeds of its sides.

- **Ranges.** The acceleration stays within the full brakes and the full drive of the vehicle, and the turn within its
  steering angle. The turn changes at most by `turn_rate_margin` (1.5) times the most steering rate. The acceleration has no
  rate limit, so an urgent stop passes at once.
- **Unchanged.** A valid command within all limits passes unchanged.
- **Start of the stop.** The causes are those of the command gate: a command that is not finite, is too old or is from the
  future, and a clock that does not move forward.
- **Braking.** The acceleration is a force per mass, and gravity comes on top: a constant 1.4 m/s² lets the F-150 gain
  speed on an 18% descent. So the stop has a plan, a speed that falls with the `max_deceleration` of the speed profile, and
  the gate brakes with that value.
  - A measured speed more than `speed_allowance` above the plan adds `speed_gain` times the excess.
  - A stop that starts while the vehicle brakes harder keeps at least that braking, so a hold on a slope does not ease.
  - A valid command that brakes harder counts.
  - When the plan is at zero, the full brakes stop what is left and hold the vehicle.
- **The measured speed** only makes the braking harder. The plan starts at the last usable one, and falls by itself. During
  the stop, a speed that is wrongly zero changes nothing. Without a usable speed, the plan runs alone. A speed is usable as
  in `assured-estimates.ads`, and for `timeout` (0.3 s) after its time.
- **Turn.** The wheels turn to straight at the rate limit.
- **Release.** The stop is latched, and the gear goes to Park. The gate passes commands again only after an explicit Drive,
  when the plan is at zero, a usable speed shows that the vehicle stands (`stopped_speed`) and the command is valid.
- **Limits or a state that are not usable** give the full brakes and straight wheels at once, latched. Without limits, the
  braking is 5 m/s². The configuration refuses such limits at the start.

`tests/direct_gate_reference.cpp` is the same step in C++, for the tests only. What the proof of the command gate does not
cover, this one does not cover either. Also:

- That the vehicle stops. The proof is about the command. The grip and the brakes decide the rest: on ice the brakes can lock
  the wheels.
- The path. The wheels turn to straight, so the vehicle leaves its curve.
- A speed that is wrong but usable. One that is wrongly zero just before the stop starts the plan at zero, so the full brakes
  come at once. One that is wrongly high brakes harder than necessary.
- Its own process. When the program stops, no autopilot is there to time out: the actuators need a watchdog of their own.

In guided mode the controller talks to the autopilot over **MAVLink** (`src/mavlink`, `sim::MavlinkGuidedLink`), with
the real messages of ArduRover and no transport. The companion computer encodes the setpoint each control cycle, as
ArduRover's guided mode takes it: `SET_POSITION_TARGET_LOCAL_NED` in `MAV_FRAME_BODY_NED`, the velocity and the yaw
rate used, the position, the acceleration and the yaw ignored. `vx` is the speed with its sign, and the yaw rate is
positive clockwise. The autopilot parses the frame when it arrives, after the actuation delay. It clamps the speed to
its cruise speed, and stops when no setpoint has come for `GUID_TIMEOUT` (3 s, an estimate). The autopilot streams:

| Message | Rate | What the controller takes from it |
|---|---|---|
| `HEARTBEAT` | 1 Hz | nothing (guided mode, armed) |
| `EKF_STATUS_REPORT` | 5 Hz | the health of the filter: its flags, and its innovation test ratios |
| `GPS_RAW_INT` | 5 Hz | the kind of fix, the time of the last fix, and the accuracy of the position and the speed |
| `TIMESYNC` | 1 Hz, on request | the offset of the clock of the autopilot |
| `ATTITUDE` | 40 Hz | the heading, and the gravity components from the roll and the pitch |
| `SCALED_IMU` | 40 Hz | the specific force (mG) and the rates (mrad/s), at the IMU mount, FRD; gravity removed |
| `LOCAL_POSITION_NED` | 25 Hz | the position and the speed along the heading; its time is the estimate's `valid_at` |
| `WHEEL_DISTANCE` | 10 Hz | the wheel speed, from the change of the distance |
| `SERVO_OUTPUT_RAW` | 10 Hz | the drive: the throttle output times the drive limits, for the direction of travel |

ArduPilot sends a message at most at 0.8 times its main loop rate (`SCHED_LOOP_RATE`, 50 Hz on Rover; a higher loop
rate is for developers), so the attitude and the IMU stream at 40 Hz, their limit on a stock ArduRover. The receiver
keeps the latest of each message. The controller does not run until it has a position, a heading, a report on the
health of the filter and the time of the autopilot.

**The quality of the autopilot's solution** (`AutopilotEstimateAdapter`; checked against the source of ArduRover 4.7.3).
ArduPilot sends no covariance of its filter (EKF3). The "variances" of `EKF_STATUS_REPORT` are the square roots of its
innovation test ratios: 1 is an innovation at the gate, and the filter rejects a reading above it. The adapter builds the
covariance:

- While the filter uses the fixes, the deviation of the position and of the speed is the accuracy that the receiver
  states, or a declared one for its kind of fix. An innovation of more than one deviation (the ratio times the gate: 5
  for the position and the speed, 3 for the heading) widens it in proportion.
- From the last used fix on, the deviation grows with the speed deviation and an acceleration error of 0.2 m/s². After
  1 s the position is `dead_reckoning`. The adapter finds this itself: without fixes, EKF3 calls its position good for 7 s.
- The heading has a declared deviation of 0.05 rad, because no message has one. The slope has 0.01.
- A quantity whose flag falls is `invalid`, and so is each one when the last report is older than 2 s.
- A jump of the position that the velocity does not explain is a step (it changes `odom_to_map`), so the pose smoother takes it.

In a GNSS outage at 4 m/s, the X-Maxx slows after 4.5 s and starts the comfortable stop after 6.7 s. After 7 s EKF3 drops
its velocity too, which is a lost speed: the emergency stop latches (`state_lost`). ArduRover's own EKF failsafe goes to
Hold then, which the simulated autopilot does not do. Its solution also does not drift in an outage, so these runs show how
the vehicle reacts, and not that the stated deviation is true.

**The clock** (`AutopilotClock`). The companion asks with `TIMESYNC` until the first answer, then once a second. The middle
of the round trip gives the offset, wrong by at most half the round trip. The clock keeps the offset with the least doubt,
which grows by 100 ppm, and the adapter widens the position along the movement by the doubt. The simulated autopilot runs
18 s ahead and 50 ppm fast.

The frames turn at the boundary: NED to ENU (yaw = π/2 − ψ), FRD to FLU. The yaw acceleration is the filtered
derivative of the gyro at the rate of `SCALED_IMU`. Two measurements of direct drive have no MAVLink source:

- No measured turn. The steering servo output leads the wheels by the steering lag and rate limit, and as a turn it
  teaches the turn-response estimate a wrong value.
- No drive sensor. The throttle output is what the autopilot commands, before the drive lag and any wheel spin. Its
  value carries the drive into the speed-driven prediction, with an unbounded tolerance, so the slip reading does not
  judge the grip from it. Without it, the disturbance estimator learns the command gap as a load and the plan stops;
  at the tolerance of the drive sensor (0.05), a 10 Hz throttle teaches the X-Maxx a dry grip of 0.33 m/s².

The harness takes the link as a template parameter (`DirectLink` by default, and direct drive is unchanged). The
autopilot publishes from the same delayed, noisy sensor record as the direct path. The companion's CPU time to parse
and encode each cycle (`CLOCK_THREAD_CPUTIME_ID`) is in the headless report and in the compute WCET.

The **X-Maxx** (`--vehicle x_maxx`, `config/vehicles/x_maxx.json`) is the deployment surrogate: a Traxxas X-Maxx 8S, a 1/5-scale RC
monster truck, stock except for an autonomy payload (compute, cameras, GNSS). It uses the Ackermann plant, model and
controller with its own setup. The Traxxas specifications (77096-4) give the mass without batteries (8.66 kg), the
wheelbase (0.480 m), the track width (0.540 m), the tires (8.4 in) and the drivetrain (shaft-driven four-wheel drive,
limited-slip differentials). The rest are start values for system identification on the real truck:

| Quantity | X-Maxx | Basis |
|---|---|---|
| Mass | 11.6 kg | 8.66 kg, two 4S packs (1.46 kg), payload (1.5 kg) |
| Center of mass | 0.24 m ahead of the rear axle, 0.19 m high | the payload on the top deck lifts it |
| IMU | 0.28 m ahead of the rear axle, 0.30 m high | the autopilot on the top deck |
| Steering | 0.45 rad lock, 4 rad/s, lag 0.08 s | a 2085X servo (0.17 s for 60° at 6 V) |
| Drive | 6 m/s² both ways, 18 m/s, 2.5 kW, lag 0.08 s | below the wheelie limit (12 m/s²); 42 mph measured |
| Tires | stiffness 8 per unit load (F-150 27), C_rr 0.03 (F-150 0.015) | soft knobby tires with tall sidewalls |
| Center differential | limited slip, bias ratio 2 | Traxxas "torque-biasing center drive" |
| Speed profile | 4 m/s cruise, 3 m/s² lateral | no one aboard; well below the rollover limit (about 14 m/s²) |
| Guidance | waypoint tolerance 0.5 m, deadband 0.3 m, recovery 1.5 m | sized for the truck |

The axle model cannot roll over. The speed profile keeps the lateral acceleration well below the limit. On flat dry
ground the truck runs all five courses with a largest lateral error of 0.01 to 0.10 m (0.03 to 0.28 m behind the
autopilot). Its solve time is that of the F-150: the same model and horizon.

**The F-150 and the X-Maxx on MuJoCo.** `--plant mujoco` drives the same truck as a body on four sprung wheels
(`MujocoAckermannPlant`). The rear wheels of the F-150 stand on a solid axle (`solid_rear_axle`) with two springs, which
moves up and rolls under the body. It has no anti-roll bar. The `sprung_body` section of the vehicle file holds the
wheels, and how far the body leans per m/s² (`pitch_gradient`, `roll_gradient`). A vehicle with no such section has no plant on MuJoCo. `on_sprung_body`
(`app_settings`) is the one place that changes the setup for this plant: the state estimator gets the lean of the
sprung body, and the ground estimator the inertia of the wheels.

This plant can roll back, tip and slide on a slope that is too steep. **A rollover ends the run as FAIL.** The vehicle has
rolled over when its center of mass is past the line through the ground contacts of two wheels, or when it is upside
down. The report gives the time and the place. In the visualizer, the vehicle then stays where it is until a reset.

## 7. The MPC

The **LTV-MPC** (`mpc_controller.cpp`) solves one QP per SQP iteration. The default is one iteration, which is
the real-time iteration scheme. The QP is condensed: the dynamics eliminate the states, so the decision vector is
`[u_0..u_{N-1}, speed slacks (z_1..z_N), friction slacks (k=0..N-1), coupled-limit slacks (k=0..N-1 for models that have
them)]`. `MpcQp` makes it and `QpSolver` solves it (§12).

Each control cycle has these steps:

1. **Reference** (§8): it gives N+1 target points. Their yaw is unwrapped to be continuous with the vehicle. It also
   gives the feedforward inputs: the curvature feedforward and `a_ff` = road load + planned Δv/dt. The controller
   tracks the *imposed* part of the feedforward (road load, curvature) separately from the speed-plan part.
   A heading command has no speed plan. Its reference speed rises from the measured speed at most at the acceleration
   that the model gives along the commanded heading, after the grade and the road load. On a grade that the vehicle
   cannot climb, the reference speed is zero. Thus the plan does not turn away from the commanded heading to gain
   speed.
   A **hold** reference (`TrackingMode::hold`, §8) has no QP. The controller gives the full service brake and the
   model's safe turn input (`fallback_turn`: the steering stays, the sides do not turn), and it forgets its plan. Its
   predicted states keep the measured pose, with the speed braked to rest at the full brake. A speed drive, which
   moves its setpoint by the planned net acceleration, thus takes its setpoint to zero.
2. **Nominal trajectory:** the previous optimal inputs, shifted by the elapsed time, rolled out from the measured state
   with the nonlinear model. The first solve uses the feedforward.
3. **Linearize** along the nominal: `z_{k+1} = A_k z_k + B_k u_k + c_k`. Where the drive cannot hold the grade, the
   prediction goes below zero speed, and two rules keep the plan on a commanded heading (§15):
   - Under a heading command, a change of the heading does not change the predicted speed.
   - At a predicted speed below zero, a turn gives no lateral acceleration.
4. **Cost:**
   - position error, split into along-track (`w_lon`) and cross-track (`w_lat`) parts by the tangent and normal of the
     reference
   - heading `w_heading` and speed `w_speed`
   - terminal states multiplied by `terminal_factor`
   - input effort relative to the feedforward
   - **input-rate cost relative to the rate of the *imposed* feedforward**. A planned change (grade over a crest,
     curvature into a bend) thus has no jerk cost. Only changes of the speed plan and feedback corrections have a
     jerk cost. Each interval counts by its length (`dt_k / step_dt`). The first interval is one control period long,
     so the cost of a rate is the same at any control rate, and the first command lies on the ramp to the next one.
   - slack penalties (L1 and L2).
5. **Constraints:**
   - input bounds and turn-rate bounds
   - a **soft** `0 ≤ v ≤ v_max`, with a slack. The QP stays feasible when the prediction goes past the range on a
     steep slope.
   - soft coupled limits (the skid-steer sides)
   - a **soft friction polygon**. It keeps the drive and the lateral tire force within `grip_margin` of the learned
     grip. The lateral force is `v·ψ̇` linearized along the nominal, less the pull of the side slope. The polygon has
     16 sides, with corners straight ahead, behind and to each side. Pure drive, braking and cornering can use the
     whole margin. Combined directions lose at most 2%.
   - With an axle layout (`MpcConfig::axle_grip`, `axle_grip.hpp`), each axle has its own polygon. The controller has
     its own copy of the layout: the frames, the mass, the drivetrain and the brake balance. An axle passes its share
     of the drive (the drivetrain split) or of the braking (the brake balance). Across the body, it passes its share
     of `a_y` and of the yaw acceleration `ṙ`. `ṙ` is the change of the model yaw rate between steps. Its grip is the
     learned grip times its share of the load, with the load transfer from the longitudinal force. The model's `a_y`
     is at the rear axle. Thus the front axle carries `(b² + k²)·ṙ / L`, with `b` the distance from the rear axle to
     the center of mass. A quick steering change thus uses the grip of the front axle. On ice at 4 m/s, the steering
     rate that the front axle carries is about 0.25 rad/s.
   - A skid-steer has one polygon for the whole vehicle. Its side layout is for the grip reading only (see Side grip
     reading).
6. **Solve** (§12) with a warm start, and apply `u_0` (ZOH). When the solve is unusable, the controller uses the
   fallback: `fallback_turn`, a gentle brake, and no warm start for the next solve.

**Ground estimator** (`ground_estimator.*`): `GroundEstimator<Model>` learns the road load, the grip and the turn
response in each control cycle, before the solve. It has its own copy of the prediction model, on the same local ground.
Its settings are the `ground_estimator` section of a vehicle file. It takes the longitudinal limits and the axle layout
of the `mpc` section (`ground_estimator_config`), so the two agree. The controller gets one `GroundEstimate`. The next
paragraphs describe its parts.

**Offset-free tracking** (`disturbance_estimator.*`): the estimator learns an unmodeled longitudinal load from the
speed error. Examples are mud, or a grade that the estimate did not capture. The plan includes the learned load. The
prediction for the speed error uses the applied drive. A speed drive applies the force that holds its speed whatever
the load, so its speed shows no load. For a speed drive (`GroundEstimatorConfig::speed_driven`) with a drive sensor, the
applied drive is the drive that the sensor reads.

**Side speed drive** (`side_speed_drive.*`, skid-steer): each control cycle, the speed setpoint moves by the net
acceleration of the first step of the plan. The plan includes the learned road load. A setpoint
ahead of the ground speed gives the sides the slip that their force needs. The setpoint stays within `slip_lead`
(1.0 m/s) of the measured ground speed, and at or above zero. This limits the windup while the sides spin or lock, and
thus how far they spin or lock. The command asks the drive to reach the setpoint in one control period. The knob
`slip_lead` sets the bound. The telemetry and the headless CSV (`speed_setpoint`) show the setpoint.

**Grip estimation** (`grip_estimator.*`) supplies the radius of the polygon from local sensors only. The estimate is the
lower of two ceilings:

- **Evidence:** a slide that the sensors confirm puts the tires at their grip. Wheels that spin or lock relative to the
  ground speed confirm a slide. A gyro that turns much less than the steering asks also confirms it. The estimate then
  drops at once to the grip that the IMU shows the tires delivered. A filter applies a cornering shortfall alone
  gradually. While no slide occurs, the estimate recovers slowly toward nominal. A shortfall is a slide only when it is
  more than `shortfall_threshold` (0.15 m/s²) and more than `noise_deviations` (3) standard deviations of its noise.
  The ground estimator gives that noise from what the readings state: the lateral acceleration of the IMU, the pull of
  the side slope (vehicles with axles), the speed times the gyro deviation, and the yaw rate times the speed deviation. While the slope
  estimate settles after the start, the pull of the slope is the largest part. Wheels spin or lock only past
  `wheel_slip_threshold` and past `speed_noise_deviations` (3) standard deviations of the speed difference. With
  `peak_slip_margin` (1.3 on the F-150), wheels also slide when they slip 1.3 times more than at the peak of the tire
  curve for the force that the IMU shows, past the stated errors. On ice this peak is at a slip ratio of 0.015, where
  the fixed threshold needs 0.4 m/s at 4 m/s. For this check, the state estimator learns the scale error of the wheel
  speed from the fixes (`StateEstimate::wheel_scale`). The check needs a drive of `slip_min_drive`, because wheels spin
  or lock only under a drive, and a speed of `peak_slip_min_speed` (1 m/s), because at a crawl a small error of the
  speed estimate is a large slip.
- **Caution** for ground that the vehicle did not feel yet: it starts low and increases with time. It increases faster
  while the vehicle uses most of it without a slide. A driver does the same: pull away gently, then push harder while
  the ground holds.
- **Headroom** (`headroom`, 1.2, on the F-150): with time, both ceilings rise to at most 1.2 times the proven grip,
  which is the most acceleration that the ground delivered, or what a later slide that a sensor confirms delivered.
  Before the first slide they rise at least to `ceiling_before_slide` (2.1 m/s²), so that the truck can hold a descent
  of 19%. A vehicle that stands for `longest_rest` (5 s) proves nothing, so both rise past the headroom, and a plan
  that holds the vehicle on a low estimate can try the ground again. A vehicle that is more than 0.5 m/s faster than
  its plan needs its brakes: the estimate then rises to the headroom at `regain_rate`.
- **After a slide** (the F-150 and the Warthog): a slide that a sensor confirms sets the estimate to `slide_fraction`
  (0.5, Warthog 0.7) of what the tires delivered: spinning tires pass about 75% of the peak, and at a drive of that
  size the wheels never stop spinning. It leaves at least `least_grip` (0.3 m/s²), because a vehicle that believes in less can neither
  steer nor brake. When the tires grip again, the estimate returns to the proven grip at `regain_rate` (1 m/s² per s).
- **An urgent stop** looks for the limit: until the tires slide, the estimate is at least `urgent_headroom` (5) times
  the proven grip. Without this, a stop of the F-150 on dry ground from 6.8 m/s took 16 m in place of 8 m, because the
  grip that the drive had proven was low. With 3 times, Park at 7.9 m/s ended 4 cm inside a keep-out zone 10.5 m ahead.
- **At rest:** below `slip_min_speed` (0.1 m/s for sides), by both the ground speed and the wheel speed, the
  estimator gets no force and no slide. Static friction holds the sides whatever force they apply below the grip, so
  the forces show nothing of it. A speed drive that holds a small turn at a crawl pushes the two sides against each
  other. Read as a moving turn, these forces gave false slides and false grip, and on mud the estimate fell while the
  plan held zero speed, so the vehicle did not pull away. At rest, caution still increases with time. Wheels that spin
  or lock under a vehicle at rest move faster than `slip_min_speed`, so they still confirm a slide.
- **The slip of the wheels** reads the grip before a slide occurs. On the brush curve, a light drive slips in
  proportion to the drive, at the tire stiffness for the normal load that the IMU senses. The extra slip past that
  proportion shows how much of the grip the drive used. Each reading gives an interval of grip, from the tolerances
  of the slip ratio and the drive. The slip ratio has two tolerances: a bound that does not average out (the rolling
  radius, `slip_ratio_tolerance`, twice `speed_sensing_tolerance` over the reference speed, and
  `speed_noise_deviations` times the scale deviation that the wheel speed states) and the white noise
  that the speed readings state. A scalar Kalman filter averages the noisy samples of the slip ratio, and the drive
  with the same gain; `slip_change_deviation` sets how fast the true slip can change. The interval then holds
  `noise_deviations` standard deviations of the filtered ratio. One noisy sample does not read a bend, and samples
  that state no noise pass unfiltered. With the noise of `noisy_sensors.json`, the slip reading is mostly silent on
  mud: the noise of the ratio is larger than the bend at the drive of a straight. The grip then rises by caution, and
  only a slide reads it:
  - A certain bend sets both ceilings to the grip that it reads. A slide shows only the lower sliding grip, and the
    slip reading restores the peak.
  - A reading that can be only proportional proves only a lower bound. This bound raises both ceilings, so a vehicle
    that leaves an ice patch can use the good ground behind it at once.
  - The slip ratio uses the faster of the ground speed and the wheel speed, and at least `slip_reference_floor`, as
    the tire model of the plant does: 1 m/s for wheels, 0 for sides, which slip as a fraction of their own speed.

  The estimator skips readings in these conditions:
  - a skid-steer that turns faster than `slip_max_yaw_rate` (0.1 rad/s): it turns with opposite forces on its sides, and the
    mean slip of its sides does not show its net drive
  - a speed below `slip_min_speed` (0.1 m/s for sides): a side at rest grips with no slip until it slides
  - an estimate that has its speed from the wheels (`wheels_aid`, in a GNSS outage): the slip is then hidden. The check
    for wheels that spin stays.
  - a light drive
  - a slip opposite to the drive, while the wheels catch up
  - cornering that is larger than the drive, because the lateral slip has no sensor and can use the grip.
  - cornering of the steered axle that is larger than its drive, when the wheel speed includes that axle (front or
    all-wheel drive). The force across the axle is its share of the cornering and of the yaw acceleration (from the
    axle layout). A steered tire that slides sideways does not roll along its heading, and the projection of its wheel
    speed onto the body then shows a slip that is not there. On the F-150 on icy incline, steering that unwinds at
    -0.3 rad/s² slid the front tires, and one such reading set the caution to 0.42 m/s² on ice of 1.3 m/s².

  After the slip reads the grip, only delivered acceleration or a new reading raises the estimate. Time and hard use
  then do not raise it.

**Slip angles** (`slip_angle.*`, `SlipAngleAllowance`, vehicles with axles): a tire needs a slip angle `α` to pass a
side force. So a vehicle with tires that grip turns a little less than its steering asks. A difference counts toward a
slide only beyond what the slip angles explain.
- **The angle of an axle** is its side force over its load and the cornering stiffness `C`. The IMU gives the force. The
  axle layout gives the share and the load of each axle (`axle_shares`). A drive or a climb takes load from the front
  axle, so its angle is then larger. `C` comes from the vehicle file.
- **Yaw rate:** `r = v/L · (tan δ − (α_front − α_rear))`. The understeer check and the demanded yaw rate allow for the
  difference of the angles, and for `axle_mismatch` (0.1) of the larger one. The mismatch covers axles that are not equal:
  other tires or pressures, or a rolling resistance that is larger on one side.
- **Lateral acceleration:** the rear axle moves sideways at `−v·α_rear`. While this speed changes, the lateral
  acceleration is less than the speed times the yaw rate. The demanded force allows for the change, after a filter of
  `change_time_constant`.
- **The size:** the allowance is `margin / (1 − cornering_stiffness_tolerance)` times the value for a linear tire of the
  stated stiffness. The tolerance (0.5) covers softer tires. The margin (1.2) covers the bend of the tire curve.
- It is an allowance and not a correction. The stiffness is uncertain, and the axle model of the plant has no slip
  angles. The allowance never makes a slide out of a difference that is none.

**Side grip reading:** with a side layout, the estimator reads the grip of the side that works hardest, not of
the whole vehicle. The sides share the drive, the braking and the side force by their loads. A turn adds the
difference of the forces on the sides that works against the scrub moment and gives the yaw acceleration of the body (`k²·ṙ`,
with `ṙ` the filtered derivative of the gyro, `ImuReading::yaw_acceleration`). A side at its grip slides along its
length, so it works against only the scrub of the other side. In a yaw reversal on ice the body lags the sides, and
the force of the path is small. Without `k²·ṙ`, the understeer check and the shortfall read this as a slide at that
small force, and the learned grip fell from 1.4 to 0.4 m/s² in one cycle. The reading finds the grip at which the delivered force puts the
hardest side at its grip (`grip_at_side_limit`). On mud, an understeer thus reads about 3.9 m/s², not the lateral
acceleration alone.

**Half-patch reading:** with the drive of each side, the estimator reads the grip from the four halves of the side
patches (`hardest_half_force`), as the plant has them. Each half meets the ground a quarter of the patch length from
the middle of its patch, with the load that `side_loads` gives it from the longitudinal and lateral forces.
- Along: the drive of its side, shared between the halves by their loads.
- Across: a share of the lateral force, plus its scrub. The scrub carries the yaw moment that the drives, the lateral
  force and `k²·ṙ` leave.
The measured forces fix only the sums. The sides share the lateral force and the scrub in the way that needs the
least grip (golden-section searches). Thus the scrub comes from the measured forces and not from an assumed grip.
`side_grip_calibration` checks the reading against the grip use of the plant (`SkidSteerPlant::side_grip_used`):
within 0.05 below the grip, and between the sliding fraction and 1.1 of the grip at the grip on ice, mud and dry
ground.
The estimator compares the demanded and the delivered force component by component, so both must be of the same half
under the same split (`hardest_half_forces`): the half and the split that the delivered reading needs least grip with.
The least split often has two halves within a few percent of each other. If each reading took its own hardest half,
a small change of motion would move it to the other half, with its force pointing another way. For the Warthog (0.9 m
patches 1.1 m apart) at 3.5 m/s, a commanded yaw rate 0.005 rad/s below the delivered one would read as a 0.6 m/s²
shortfall: a false slide, which lowers the learned grip.

**Turn response** (`GroundEstimatorConfig::turn_response`, `TurnResponseEstimator`): sides that slip turn the body less
than the difference of their speeds. The estimator learns the fraction of the commanded yaw rate that the body turns:
the gyro yaw rate over the yaw rate of the measured turn actuator, low-pass filtered (1 s for the skid-steer), between
0.1 and 1. It learns nothing while the command is below 0.05 rad/s, or while the body turns against the command. In a
yaw reversal on ice the body lags the sides and then overshoots. The reading takes the overshoot up to twice the
command, so the overshoot balances the lag. The prediction (`WithTurnResponse`) scales the yaw rate and its Jacobians by
the estimate, and the feedforward turn divides the curvature by it. The turn weights weigh the yaw rate of the body, so
they scale with the square of the estimate. The estimate is on the headless CSV (`turn_response`). The Ackermann does
not use it: there an understeer is a slide that the grip reading takes, and more steering makes it worse.

**Speed-driven sides** (`GroundEstimatorConfig::speed_driven`): the sides hold a speed, so they can push harder than the
commanded drive. The reading then does not clamp the drive to the command. Without this, spinning sides on ice read
as a low grip, and the estimate locked low.

**Drive measurement:** the drive comes from a `DriveMeasurement {value, tolerance}`. The interface of the vehicle
reports its best source (torque sensor, motor current, or a CAN torque estimate) with its uncertainty. When the vehicle
has no source, the estimator infers the drive from the IMU and the learned load, with an unbounded tolerance. It then
does not read the slip against that drive.

A motor also turns its own wheels faster while the vehicle accelerates, and the tires do not pass that part of the drive.
`GroundEstimatorConfig::wheel_inertia_ratio` takes it off a measured drive, from the IMU acceleration. No vehicle file
sets it, because the wheels of the axle model spin up only when they slip. For the plant on MuJoCo, `on_sprung_body`
takes it from the tires in the vehicle file.

On a real vehicle and on MuJoCo, the rolling resistance slows the wheels. The tires then pass the drive less that
resistance, and a wheel that rolls free already slips a little. With `rolling_resistance_in_wheels`, the estimator takes
the force of the tires from the IMU and the drag of the air (`air_drag`). The rest of a measured drive is the resistance,
and its slip comes off the measured slip. Without this, light braking on mud reads as slick ground. The rolling resistance
of the built-in plants acts on the body, so only `on_sprung_body` sets the two values.

**Tuning:** `MpcWeights`, `MpcConfig` and `GroundEstimatorConfig` hold the main tuning. The vehicle files in
`config/vehicles/` hold the starting point for each vehicle (section 13). The skid-steer uses a lower cruise speed, and
lower turn weights because its turn input is a yaw rate.

## 8. Guidance

- **Guidance runner** (`guidance_runner.hpp`): it holds the guidance command (a heading and a speed, or a route of
  waypoints). At each control cycle it takes a `GuidanceObservation`: the state estimate, the IMU reading when there is
  one, and the ground estimate of the same cycle. It gives the reference trajectory. It times the
  waypoints, the arrival dwell and the impasse evidence from the estimate's `valid_at`, because that is when the vehicle
  was where the estimate says. It uses no plant, no simulated sensor
  and no simulation clock, so a vehicle runtime uses it as the simulation does.
  - `GuidanceParams` holds its settings: the waypoint tolerance, the cross-track deadband (1 m), the projection window
    (5 m), the recovery distance (4 m) and floor (0.15), the arrival settings and the impasse settings. Each vehicle
    setup has its own (the `guidance` section of its vehicle file).
  - Its `WaypointMission` follows the progress along the path from the measured position, at the control rate. Each
    update searches only `projection_window` from the last progress. The first update searches the whole path
    (`Path::project_along`): of the points no more than `start_slack` (1 m) farther than the nearest, the one whose
    heading is nearest to the vehicle's, so that a start where the path crosses itself is on the branch along the
    heading. On a closed path, a first progress within `start_slack` of the end of the loop is at its start.
  - `GuidanceStatus` reports to a supervisor: the mode, the gear, the progress, the distance traveled, the lateral
    error, the next waypoint, the laps, the impasse reports, the route number, the log of passed waypoints, and these
    end states. `path_end_reached`: the progress reached the end of an open path, and the vehicle can still move.
    `arrived`: the vehicle stayed within the waypoint tolerance of the final waypoint, slower than `stopped_speed`
    (0.2 m/s), for `arrival_dwell` (1 s). `parked`: in Park, the vehicle stayed slower than `stopped_speed` for
    `arrival_dwell`.
  - **Motion state** (`motion_state.hpp`): the vehicle is `Driving`, `Stopping` or `Holding`
    (`GuidanceStatus::motion`). Each cycle, the guidance collects a `StopRequest` for each reason to stop: its cause,
    how hard it brakes (`StopKind`), whether it follows the course or a heading, and the place where the vehicle must be
    at rest. `resolve_stops` gives the one stop that satisfies them. The hardest braking wins. Of equal kinds, the first
    cause in this rank wins: emergency stop, zone breach, near block, Park, position lost, planned stop, arrival, no
    command. A
    comfortable stop keeps the nearest place of the comfortable requests on its way. `next_motion` is a pure function
    of the state before, that stop and the measurements:
    - No stop: the vehicle drives.
    - Emergency stop, zone breach, Park and position lost: the vehicle holds once it is slower than `stopped_speed`, and
      the hold goes on when it slides.
    - Planned stop (short of a block, or where the vehicle waits for a new route): the vehicle follows its command to
      the place. It holds only while it is at rest there.
    - Arrival and no command: the vehicle holds at once.

    A hold keeps the heading at which it started, also when its cause changes. A change of the gear starts it again. The
    guidance looks ahead for blocks only in Drive, and in Park or with a lost position while the vehicle still moves.
    The command is one of three: none, a heading command or a route. The gear and the latch of the emergency stop are
    separate from both.
  - **An estimate that is less certain** changes how the vehicle drives:
    - A stop short of a zone or of lethal ground keeps the stop margin: `lethal_margin` and two standard deviations of
      the position. The test for a zone breach uses the best estimate alone.
    - In dead reckoning, the vehicle drives on, slower from a standard deviation of `slowing_position_deviation` (2.5 m)
      to a third of the speed at `most_position_deviation` (5 m). Past it, the position is lost: the vehicle stops in
      comfort along its path and holds. The hold is not latched. It ends when a fix corrects the position again, or
      when the deviation is not above 2.5 m. A deviation that is not finite counts as a lost position.
    - On an estimate of the backup (`StateEstimate::from_backup`), the vehicle drives on at `backup_speed_share` (0.5) of
      the speed, because the next failure has no backup. It slows with 0.5 m/s² of
      braking at most, with what the brakes need to hold the speed on a descent. On a steep descent it keeps its speed
      until the slope eases: on ice, the brakes have no grip to spare there. The report and the visualizer give a warning.
    - A position that fixes correct is never lost, however large its standard deviation is.
    - Until the estimator aligns the heading for the first time, the vehicle drives at 1 m/s at most. The movement shows
      the heading.
  - **Gear** (`Gear`, `set_gear`): Drive follows the command. Park stops the vehicle and holds it:
    - It stops along the path with the stopping reference (`Course::stopping_reference`). In heading mode it stops on the
      heading of the command. When the vehicle is beside its path (past `cross_track_deadband`) or faces away from it, it
      stops on the heading that it has (`make_heading_stop_reference`): the MPC would speed up to reach a stop on the path. Each step
      decelerates at the least of the cap, the brakes within the margin and the drive grip margin of the learned grip.
      `StopKind::comfortable` caps the deceleration at the profile's `max_deceleration` and keeps the planned brake
      margin. `StopKind::urgent` has no cap and uses all the brakes (`brake_margin` 1.0), within the learned grip; with
      no ground map it brakes at the comfortable deceleration. Park uses the comfortable stop.
    - **Park near a zone or lethal ground:** Park brakes at least as hard as the zone or the block ahead needs. Along the
      path, the stop keeps `lethal_margin` to the block, as the plan in Drive does. When the block itself is nearer than
      the planned braking, the stop is urgent (`urgent_stop`). Off the path and on a heading command, the stop is urgent
      when the planned braking does not keep the margin on the heading that the vehicle has, or on its turn onto the
      commanded heading. In a zone that the vehicle does not drive out of, the stop is urgent too. Park does not set
      `blocked`, because a block asks the planner for a way around. From 7.9 m/s with the drive on, the F-150 needs
      9.8 m to stop with all its brakes: nearer than that, no stop keeps it out of the zone.
    - **Emergency stop** (`emergency_stop`, `release_emergency_stop`, `GuidanceStatus::emergency_stopped`): the gear
      goes to Park with the urgent stop, and it latches. Drive is refused (`std::logic_error`) until the release; the
      release leaves the gear in Park, so the vehicle moves only after an explicit Drive. Routes and heading commands
      are still taken while it is latched, and the vehicle stays stopped. A reset keeps the latch. From 8 m/s on flat
      dry ground the F-150 stops in about 9 m, against 25 m in Park.
    - The operator engages it, or the controller's solves do (`emergency_stop_cause`): the runtime tells the guidance
      after each solve whether the solution was usable (`report_solve`; one that the check of §12 rejects is not), and
      solves that fail without a usable one
      between them for `solver_failure_time` (0.5 s) engage it. Failures at a time that is not finite engage it at once.
      While they fail, each cycle's fallback command already brakes at half the deceleration limit. Once at rest, the
      hold needs no solve. In the sweeps no solve fails, so the trigger changes no run.
    - Below `stopped_speed` the reference becomes the hold (`make_hold_reference`, `TrackingMode::hold`): the pose and
      yaw where the vehicle stopped, at zero speed. The MPC answers it with the full service brake (§7).
    - Drive resumes the route from the vehicle's projection. In Drive, before any command and after an open route
      arrives, guidance also gives the hold. A parked vehicle gives no impasse report (§11).
  - **Append** (`append_waypoints`): an open route takes more waypoints after its end. The new course
    starts at the vehicle (when it is more than 1 m from the first point), goes through the waypoints not yet passed,
    then through the new ones, which are the next route. The controller keeps its plan, so the vehicle drives on
    through the join. After arrival the append starts a new leg from rest. A closed route takes no append
    (`std::invalid_argument`). `waypoints_after_append` gives the waypoints of that course, without the change, for the
    request to the planner. The log keeps each passed waypoint with its route and its index in that route
    (`WaypointLog`), across replaced and appended routes.
  - **Ready course** (`follow_course`, `append_course`): the same as `follow_waypoints` and `append_waypoints`, with a
    course that the planner built. The course of a long route takes seconds to build, and a control cycle cannot wait
    for it. While the planner builds the course of an append, the vehicle drives on. So that course keeps the curve of
    the old legs, with `searched` points on them (`shape_of_leg`). A spline alone bends the last leg towards the new
    waypoints. The guidance takes the course when the vehicle is on it, within the waypoint tolerance, and has the same
    waypoints left. If not, the guidance builds the course again from where the vehicle is. That occurs, for example,
    on the last meters before the old end, where the turn to the new waypoints starts.
- **Path** (`path.hpp`): a centripetal Catmull-Rom spline through the waypoints, sampled by arc length, with
  projection. Each waypoint is `required` or `suggested` (`WaypointKind`). The path passes through both, and the
  vehicle drives for both. A suggested waypoint (a breadcrumb) is recorded but not scored: `mission_passed` counts only
  required waypoints. A duplicate pair of points merges to required when either is required. The last waypoint of an
  open path is always required. The projection searches the samples, then refines on the segment of the best sample and the segments
  next to it. On a closed path the segments next to the seam are the first and the last segment.
  - **Within the turning radius** (`Path::within_turning_radius`): the course follows the path that the vehicle
    drives through the waypoints at no turn tighter than `min_turning_radius`. A kinematic follower drives the spline.
    Its curvature is the spline's curvature, corrected for the lateral and heading errors like a critically damped
    system over half the radius, and at most that of the radius. Where the spline is no tighter than the radius, the
    course is the spline. Where it is tighter, the course turns at the radius and comes back onto the spline. A closed
    course is the follower's second lap, started where it passes the first waypoint. The waypoints keep their
    positions; each waypoint's distance is where the course passes nearest to it. The reference, the speed profile and
    the impasse check all use this path, so the MPC never tracks a turn that the steering cannot make.
- **Speed profile** (`speed_profile.hpp`): `v(s)` comes from the cruise speed and the lateral-acceleration limits. A
  forward (acceleration) pass and a backward (braking) pass then limit it.
  - **Grade:** with a `GroundCapability` (terrain, body and limits), the passes use the *available* net acceleration
    (`min(comfort cap, drive limit − road load)`) and deceleration. The plan holds speeds that the drive can reach
    uphill and that the brakes can shed downhill. Before an impassable slope, the plan goes to zero. The passes count
    the distance along the slope, so a climb needs the energy of its height.
  - **Cornering:** on known ground, the plan keeps its cornering within `grip_margin` of the remaining grip. The
    remaining grip is what the road load and the pull of the side slope leave. The margin is for the uncertainty of
    the cornering, so it applies after the side slope. A slope that the tires hold at a crawl does not stop the plan.
  - **Axles:** with an axle layout (`GroundCapability::axles`), each axle corners, brakes and drives within its share
    of the grip, as in the controller. Where the curvature changes, the yaw rate changes. The plan then also keeps the
    force that starts the turn (`yaw share × v²·κ'`) within the grip of each axle. `PathPoint::curvature_rate` gives
    `κ'` over a 2 m baseline. Down a grade, the front axle's share of the braking thus lowers the corner speed.
  - **Sides:** with a side layout (`GroundCapability::sides`), each side corners, brakes and drives within its
    share of the grip, by its load with the load transfer. Where the curvature changes, the outer side also carries
    the force that starts the yaw (`k²·v²·κ'` over the track width). The plan leaves out the scrub moment: it does not
    change with speed, so a lower speed cannot relieve it, and on mud it gave false impasses.
  - **Drive swing:** braking starts only after the controller swings its drive from holding speed to the planned
    braking. The swing occurs at `drive_swing_rate`, the rate that the jerk weight allows. Each speed is thus no
    faster than the plan at the point that the vehicle reaches by the end of the swing. Up a climb into a crest, the
    swing is long. On an open path, the rest at the last sample is where the braking for the end stops, not where it
    starts. The look-ahead thus ends at the sample before it, and the plan moves up to the end. The replan within the
    learned grip uses the same samples of the path, with one at its end.
  - **Brake margin:** braking keeps a part of the brakes in reserve. The plan uses `brake_margin` (0.8) of the brake
    limit. The controller uses the rest to catch up with the plan when it arrives too fast. Where only the full brakes
    can hold a descent, the plan holds speed. Where even the full brakes cannot hold it, the plan speeds up by the
    amount that gravity exceeds them. The margin thus keeps a passable descent passable.
- **Impasse check** (`find_impasse`): it drives the profile from rest within `drive_grip_margin` (the grip margin of the
  controller), from the start of the path or from a given distance along it, over the distance along the slope. It
  reports the first place where the vehicle stops, and the cause. When the plan comes to rest before the place that
  stops it (the drive swing before a cliff), the report gives that place. The causes are:
  - **tipping**: with a tipping geometry (`GroundCapability::tipping`), the vehicle tips over its rear edge (a climb),
    its front edge (a descent) or its side (a side slope). Momentum does not carry the vehicle past it. The geometry
    (`tipping.hpp`) comes from the frames: the center of mass over the support polygon of the wheel contacts or the
    side patches. The line of gravity through the center of mass must meet the slope plane inside the polygon. The
    static limits (uphill, downhill, across) are 69°, 63° and 47° for the F-150. They are 45°, 45° and 51° for the
    Warthog, and 52°, 52° and 55° for the X-Maxx.
  - a **climb**: the load along the path (grade, rolling resistance and drag) needs more than the drive grip margin of
    the grip or more than the drive, with the momentum that the vehicle has,
  - a **descent**: the brakes cannot hold it within the grip margin,
  - a **side slope**: the load along the path fits the grip, but the grip across the path, for the side slope and any
    turn, takes what the drive needs. The report gives the slope across the path.
  - a **turn**: where the path curves tighter than `min_turning_radius` (full lock of an Ackermann vehicle; zero for a
    skid-steer, which can pivot), the vehicle drives the path within that radius (see **Path**). The first waypoint
    that this path passes farther than `turn_tolerance` (the waypoint tolerance) from is the impasse. A suggested
    waypoint that the turn misses is not an impasse. A short tight
    kink that the vehicle passes within the tolerance stays traversable. The follower turns only when the path does,
    so it swings wide. At the hairpin exit of the F-150 it predicts a miss of 1.8 m, and the vehicle misses by 1.8 m on
    flat dry ground.
    This check needs no ground map, and it runs before the drive check reaches that waypoint.

  The headless runner prints the result for the course from its start.
- **Traversability map** (`costmap/`, `ground_costmap.hpp`): a layered costmap, as nav2 costmap_2d, with a confidence
  for each value. Route previews and the headless route verdict use it (see **Planner map**). Execution checks do
  not use it.
  - **Confidence:** each value carries a confidence from 0 (nothing known) to 1 (certain). `fuse` takes the mean of
    the sources of one property, weighted by the odds c / (1 − c). A confident source thus dominates, and a source of
    confidence 1 overrules the others. The fused confidence is 1 − Π(1 − cᵢ).
  - **Ground map** (`GroundMap`): the ground properties (grade east, grade north, grip, drag) from named sources. The
    sources are fields, sampled on demand. `terrain_source` and `surface_source` give the `Terrain` and the
    `SurfaceField`, each with its confidence.
  - **Costmap** (`Costmap`): a grid of square cells over `map`. Each cost layer gives a cost and a confidence for each
    cell. The layers fuse by confidence. The confidence of a cell does not change its cost. A cell that no layer
    knows has the cost of unknown ground (see **Unknown ground and risk**). A cell is lethal (254) when a layer says lethal with at least
    `lethal_confidence` (default 0.9), and no layer of more confidence gives another cost. A lethal cost of less
    confidence makes the cell very expensive (at most 252), not lethal, but the map keeps that the cell is called lethal
    (`called_lethal`), for heading commands. `rebuild` samples the layers again in all cells
    or in a window. `cover` moves the map to another area and samples only the new cells, on several threads. The cells
    are in square tiles (`TileGrid`), and the map can hold a part of its grid only. A cell that it does not hold has
    no information and the inscribed cost, and route search does not go there. The export gives the nav2 values: 0 free, 1-252 graded, 253 inscribed, 254 lethal, 255 no
    information.
  - **Inflation:** around each lethal cell, inflation gives the inscribed cost (253) to the cells within the
    footprint's inscribed radius about `base_link`. Out to the circumscribed radius plus a margin (0.5 m), the cost
    falls as 252 · exp(−3 · (d − r)).
  - **Footprint cost:** `footprint_cost` gives the highest cost under the outline at a pose. `path_cost` gives the
    highest and the mean cost along a sequence of poses, and the distance to the first lethal cell under the outline.
  - **Ground cost layer** (`ground_cost_layer`, `assess_ground`): the cost of a cell for one vehicle. The cell is a
    plane with uniform grip and drag. The check tries 16 headings at the crawl speed of `find_impasse`, with the
    tipping geometry, `available_acceleration` and `available_deceleration`. The cell is lethal when no heading holds. The cost thus
    does not depend on the direction of travel. A flank that the vehicle cannot climb is not lethal when the vehicle
    can cross it. `find_impasse` stays the check of the direction. Below lethal, the graded cost is a weighted sum of
    four terms. Each term is from 0 to 1:
    - the slope angle over 45 degrees,
    - the share of the capability that the best heading needs,
    - 1 − the grip multiplier,
    - the rolling resistance over the drive limit.

    A slope of 45 degrees or more has the highest graded cost (252) for any vehicle. The confidence of a passable
    cell is that of its best known ground property, and the confidence of a lethal cell is the least of them.
  - **Unknown ground and risk** (`UnknownGround`, `GroundCostParams::risk`): the cost is that of the best estimate of the
    ground, and uncertainty costs nothing by itself. Where little is known, the vehicle assumes level ground with the
    grip and drag of `wet` (`costmap.ground.unknown`: 0.55, 1.0). The assumption is one more source of each property,
    with confidence 0.1, so any real source outweighs it. Ground that nobody knows costs 28 for the F-150, 31 for the
    X-Maxx and 41 for the Warthog. That is more than dry ground and less than mud, a stream or ice. With `risk` k above 0
    (default 0), the cell costs as ground that is k standard deviations worse in slope, grip and drag. The deviation is
    σ = s · √(1 / c − 1) from the fused confidence c and the reference spread s of the property (`grade_spread` 0.05). Risk makes no cell
    lethal. Only the cost has the assumption and the risk: lethal ground, the drive check and the
    headings of search use the ground map as it is.
  - **Confidence from source to cell:** a confidence goes through four steps from a source to a cell of the costmap.
    1. *Source.* A preset file states one confidence for all its properties (`confidence`, default 0.6). A learned
       reading gets c = s² / (s² + σ²) from its standard deviation σ and the reference spread s of its property
       (`costmap.learned.grip_spread` 0.2, `drag_spread` 0.5), times the chance that the cell was under the outline.
    2. *Ground map.* The sources of one property fuse by their odds c / (1 − c) (`fuse`): value = Σ oᵢvᵢ / Σ oᵢ,
       confidence = 1 − Π(1 − cᵢ). With the odds of learned readings equal to s² / σ², this is inverse-variance fusion.
    3. *Cost layer.* When no heading holds on the fused values, the cell is lethal, with the **least** confidence of its
       four properties (grade east, grade north, grip, drag). Otherwise the assumption for unknown ground joins the
       fusion of each property, `risk` makes the result worse, and `assess_ground` gives its cost (0 to 252). The
       confidence is then the **highest** of the four.
    4. *Cell.* The layers fuse as in step 2. A layer that says lethal with at least `lethal_confidence` (0.9), with no
       layer of more confidence against it, makes the cell lethal (254). Below that, a lethal cell costs 252.

    Worked example: an F-150 on flat ground that the surface preset calls dry (grip 1.0, confidence 0.6) slides on ice.
    - Reading: the tires deliver 0.88 m/s² with the wheels spinning. σ = √(0.05² + (9.81 · 0.01)² + (0.15 · 0.88)²)
      = 0.172 m/s² (`acceleration_tolerance`, g × `grade_tolerance`, `sliding_tolerance`). Divided by the nominal grip
      8.8 m/s²: grip 0.100, σ 0.0195.
    - Source: c = 0.2² / (0.2² + 0.0195²) = 0.990 (odds 105) in a cell well inside the outline. In a cell 2.5 cm
      inside the edge, with `position_tolerance` 0.05 m, the chance is Φ(0.5) = 0.69 and c = 0.68. A cell 10 cm
      outside has the chance Φ(−2) = 0.023, below `least_presence`, and gets nothing.
    - Ground map: grip = (1.5 · 1.0 + 105 · 0.100) / 106.5 = 0.113, confidence 1 − 0.4 · 0.010 = 0.996.
    - Cost layer: the assumed 0.55 of confidence 0.1 moves the grip only to 0.114. The grip term adds
      0.2 · (1 − 0.114) = 0.18 to the graded sum, and the capability term grows, because the crawl load is a larger
      share of the low grip. The cost is 64.8, with the confidence of the grip, 0.996. The dry cell costs 6.9, where
      dry ground that is certain costs 5.3.
    - Cell: 64.8 on the ice and 6.9 on the dry ground.

    Properties of this design:
    - *A well known property counts fully.* A precise grip reading changes the cost also where the slope is poorly known.
    - *Uncertainty is not a cost.* It acts only through `risk`. The research and the decision are of 2026-12-27: planners
      that model uncertainty keep it apart from the value (CVaR of the traversability in STEP, arXiv 2303.01614), and
      unfamiliar ground is better judged with a physical assumption than avoided (PIETRA, arXiv 2409.03005).
    - *The reference spreads set how a measurement weighs against a preset.* A preset's 0.6 has the odds of a reading
      of σ = s · √(0.4 / 0.6) = 0.82 s: 0.16 for grip and 0.41 for drag. A grip reading more precise than 0.16
      outweighs the preset.
    - *Lethal needs confidence, impassable does not.* The cost map (`costmap()`) is lethal only at
      `lethal_confidence`. The search map (`search_costmap()`) makes ground that no heading passes lethal at any
      confidence, because the drive check (`find_impasse`) rejects it at any confidence. Both read the same fused
      values; only step 4 differs. The verdict takes the path cost from the cost map and the lethal ground under the
      outline from the search map.
  - **Planner map** (`planning/planner_map.*`, `PlannerMap`): the map of one vehicle at one site (`PlannerWorld`).
    The application gives it two ground sources: the active terrain (with the DEM) and the active surface. Each source has the
    `confidence` of its preset file (default 0.6). The costmap covers the area of the `costmap` settings section
    at the start (default x −50 to 160 m, y −50 to 100 m, 0.5 m cells). It has the vehicle's ground cost layer and outline. A
    terrain-unaware planner has no planner map, unless there are zones: all ground is then unknown. `judge` gives the path cost of a path, with poses about half a cell
    apart. Where the outline first covers a cell that is lethal on the search map, it gives an impasse of kind `lethal_ground`. A build of the
    default area takes about 0.1 s on 8 threads.
  - **Area of the planner map** (`planning/map_area.*`, `costmap.growth`): the map covers the course of each request before
    the planner judges it (`RoutePlanner::widened_for`), and the place of the vehicle, which the control side reports
    once a second (`PlannerThread::follow`). When the map does not reach `clearance` (20 m) past them, it grows to
    `margin` (60 m) past them.
    - The new area is a box around the old one, the start area and the course. When it is larger than `largest_box`
      (1 km²), it is the box around the course alone. When that is too large too, it is a strip of the margin on each
      side of the course and of the lines between its waypoints. A way around is then possible on the strip only.
    - The cells stay on one lattice, so a wider map equals a map built there. What the vehicle sensed and learned is on
      that lattice out to 1000 km, also where the map did not reach.
    - 500 × 500 m takes about 1.4 s, and a strip for a course of 3.4 km about 2.5 s (3.6 million cells, 8 threads).
      The control side does not wait for it.
    - A change of the surface, the terrain, the vehicle or a knob builds the map again over the same area. Only a
      teleport starts with the first area again (`PlannerThread::move_to`).
  - **Which confidence blocks what:** at the default confidence 0.6, no cell is lethal, and a cliff is very expensive
    (above 150). A route over it is impassable all the same: the drive check (`find_impasse`) finds it as a climb on the
    center line, and `judge` finds it under the outline. A heading command stops short of it. The guidance on a route
    stops only for cells of at least `costmap.lethal_confidence` (0.9): the planner accepted the route, and a map of
    moderate confidence that is wrong must not stop the vehicle on it.
  - **Zones** (`costmap/zones.hpp`): keep-out and keep-in zones are simple polygons in `map`. They are rules, not
    knowledge of the ground, so they have no confidence and do not fuse with the layers. `broken_zone` checks the
    outline of the vehicle against the polygons themselves, not against cells. `PlannerMap::judge` uses it for each pose
    of a path, with `costmap.zone_margin` (default 1 m), so a zone counts beyond the area of the costmap too. The
    impasse has the kind `keep_out` or `keep_in`. A path that starts in a zone may leave it, but not come back. A path
    that starts within the margin of a zone may leave the margin, but not enter the zone. The clearance to the keep-in
    zones comes from one zone at a time, so keep-in zones that the vehicle drives between must overlap by more than the
    vehicle and its margins.
  - **Zones in search:** the zones are a cost floor (`Costmap::set_floor`) of the inscribed cost on the search map only.
    Search may leave inscribed cells but not enter them, so a vehicle in a zone finds a way out, and lethal ground in the
    zone stays closed. The floor reaches past the zone margin by the error of the grid: a cell diagonal, and the swing of
    the outline in half a heading bin (together 0.9 m for the F-150). A searched path thus keeps the margin. A waypoint
    nearer to a zone than that is reachable on a leg as drawn, but not by search. From a start outside the zones,
    `SearchParams::forbids` closes the zones themselves, so that a way out of the margin does not go through the zone.
  - **Zones in execution** (`ZoneGuard`, `GuidanceRunner::set_zones`): the guidance checks the outline against the
    polygons with no margin. The stretches of a course that break a zone depend only on the course and the zones, so the
    guard finds them once for each change, over the whole course. Each cycle looks up the next one. It blocks the course
    as lethal ground does: a stop `lethal_margin` short of it, then a hold. When the block itself is nearer than the
    planned braking, the vehicle makes an urgent stop (`urgent_stop`).
  - **Zones on a heading command:** each cycle, the guard follows the turn from the vehicle's heading onto the commanded
    heading, then the heading. The radius of the turn comes from the speed, the comfort limit and the learned grip. The
    vehicle stops short of the first zone and holds its heading. The stop starts 0.7 s of travel early (`brake_reaction_time`), for the swing from
    the drive to the brakes: on ice the plan uses all the grip, so a late start cannot be made good. On ice a vehicle at
    speed can also fail to make the turn. So it goes no faster than it can stop short of a zone on the heading that it has,
    but at least at a crawl (1 m/s), so that it can turn away.
  - **Lethal ground on a heading command** (`GuidanceRunner::block_on_heading`): the guidance walks the same way over the
    local costmap (`HeadingWalk`), as far as the map reaches, and treats lethal ground as it treats a zone: the vehicle
    stops short of it, holds, and goes no faster than it can stop short of it on the heading that it has. A vehicle whose
    outline covers lethal ground holds, as on a route: no command drives it on. No planner checked the way, so a cell
    that the local map calls lethal counts at any confidence (`Costmap::called_lethal`), also at the 0.6 of the preset
    maps. A vehicle on a route that is off its course uses the walk with the rule of the route (0.9). A headless run on a
    heading command fails when base_link drives over ground that is lethal in the true terrain (`LethalGroundWatch`).
  - **Zone breach** (`GuidanceStatus::zone_breach`): the outline at the measured pose breaks a zone. In Drive, the vehicle
    makes an urgent stop and holds. A route or a heading command that the vehicle took while it was in the zone may drive it
    out, once. The command that took it in does not count, and a change of the zones ends the permission. A heading command
    is the operator's nudge: it starts when the vehicle is slow, it goes at `nudge_speed` (1 m/s) at most, and the vehicle
    holds when the turn and the heading do not lead out within 200 m. The breach is a state, not a latch and not a cause
    of the emergency stop.
  - **Zone changes** (`zone_input.*`, `RouteSupervisor::zones_changed`): a new list of zones replaces the active one, as the
    zone set `session`. The guidance gets it at once, in the control loop. The planner builds its map again and keeps the
    lethal ground that the vehicle sensed (`RoutePlanner::change_zones`). What was planned with the old zones is planned
    again: the request in work, an answer that waits to be taken, and the operator's route that waits for approval. A way
    around is dropped, and the block asks for it again if it is still there.
  - **Way out of a zone** (`way_out_of_zones`, `search_path_out`): a vehicle that stands in a breach asks the planner once
    for each place where it stops. The search has no goal point. It ends at the first pose whose outline is clear of all
    zones by the margin, and its heuristic is the cost to the nearest free cell. The way ends there, on ground where the
    vehicle can stop, and it goes through the approval gate. It is dropped when the vehicle moves on (a nudge) or when the
    zone goes away. A command that already drives the vehicle out gets no other way.
  - **Turning away from a zone at the nose:** a vehicle that pivots turns in place onto the heading. Until it is on the
    heading, it goes no nearer to a zone than its corners need for that turn, because on mud it turns much slower than
    it drives. An Ackermann vehicle needs room to roll through the turn. With less than that, it holds: it has no
    reverse.
  - **Way back to the course** (`way_back_to_course`): the check of the course does not cover a vehicle that is off it,
    for example at the start of a route beside the vehicle. Then the guidance looks along the heading that the vehicle
    has, for zones and for lethal ground on the local costmap. It goes no faster than it can stop short of them. Near a
    zone it goes back as an operator would nudge it: a heading command toward the course at a crawl, with the checks
    above. Near lethal ground it stops short and holds.
  - **Proof that no way exists** (`SearchParams::proof_after`): after 50 000 poses, the search checks once whether any
    way is possible. It spreads from the goal through the cells where the vehicle passes on at least one heading, with no
    turning radius. When that does not reach the start, there is no path, and the search ends in about 1 s instead of at
    its limit of 2 million poses. Before that, the search drives its moves back from the goal. When fewer than 5000 poses
    lead into the goal and none of them from the start, the goal is closed: for example, a waypoint on an icy slope that
    the vehicle holds on a few headings only, with no room to turn onto them. When the turning radius closes the way
    anywhere else, the search still runs to its limit.
  - **Search map** (`PlannerMap::search_costmap`): route search uses a second costmap with the same layers. There,
    ground that the vehicle cannot pass on any heading is lethal at any confidence. The drive check rejects that
    ground at any confidence, so search must not go through it. The verdict and the visualizer use the first map.
  - **Grip of the planner's verdict:** the planner judges a route on the grip of the map, as the costmap does. That
    is the nominal grip of the vehicle × the fused grip multiplier of the ground map (the surface and the learned
    ground). The planner gives the drive check a copy of its ground map that does not change
    (`PlannerMap::ground_snapshot`, `GroundCapability::ground_map`), so a preview that another thread reads stays
    the same. The learned grip starts cautious. It sets
    the speed of the vehicle, not the ground that the planner calls passable. Before a steep climb, the speed that it
    allows can be zero. The vehicle then holds, and a replan after the hold sends the rest of the route again. The
    learned resistance counts in the verdict, because it is a measurement. The verdict on an impasse report (§11) uses
    the learned grip.
  - **Lethal ground in execution** (`GuidanceRunner::set_local_costmap`): the guidance on the vehicle has its own
    local costmap. `local_map_of` builds it with the planner's cell size, as a square of `costmap.local_size`
    (default 60 m) around the vehicle. Each control cycle, `Costmap::recenter` moves the map by whole cells to the
    vehicle. It copies the cells that stay, samples the layers only in the new cells and inflates again.
    The guidance then gets the path cost of the course from its progress, with poses half a cell apart, as far as the
    outline stays on the map. Where the outline first covers lethal ground, `GuidanceStatus::blocked` gives an
    impasse of kind `lethal_ground`. The speed plan then brings the vehicle to rest `lethal_margin` (default 1 m)
    short of it (`VehicleCondition::stop_at`): a backward pass of `brakeable_speed` from the stop, within the learned
    grip. At rest within the waypoint tolerance of the stop, the guidance holds the vehicle on the brakes and sets
    `held_short`. Its impasse report carries this block, and the planner's verdict counts it (§11). When the ground
    clears, the guidance goes on. The MPC has no map. Only the stop point reaches it, through the reference. The cost
    below lethal does not change the speed: cost measures traversability, not a wanted speed.
    The control runtime owns the map (`LocalMap`).
  - **Ground of the local map** (`LocalMap`, `GroundSnapshot`, `SensedGround`): the map knows only what a vehicle can
    know. The simulated ground reaches it only through the sensors.
    - A vehicle can state its own cell size and size of the map (`local_map` in its file). The X-Maxx has 0.25 m cells on a
      40 m square: about 1.7 ms more for each control cycle than 0.5 m on 60 m, where 0.25 m on 60 m takes 4 ms more.
    - The prior is a snapshot that the planner sends (`RoutePlanner::ground_due`): the stated ground, and apart from it
      what the vehicle learned on earlier drives (`PlannerWorld::earlier_drives`, empty until drives are saved). It has
      no reading of this drive. The local map holds those itself, so no reading counts twice, also when a message is
      late or lost. The planner sends it when it first knows where the vehicle is, when the vehicle is more than 50 m
      from the middle of the last one, and when its map is built again. The square reaches 70 m past the local map on
      each side, so 20 m are left when the next one is due. A new world drops a snapshot that nobody took. Without a
      snapshot the ground is unknown: it costs as unknown ground and is not lethal. A new snapshot samples only the cells
      that differ from the last one.
    - Sensed ground (`costmap.sensing`: `enabled`, `range`, `confidence`) replaces the prior for each property that it
      gives (`GroundSourceKind::sensed`). With no value for `enabled`, the sensor set states whether the vehicle senses
      the ground (`senses_ground`): `perfect` does, the realistic sets do not. It does not fuse with it: a dry map and sensed ice, both of confidence 0.6,
      would give their mean at confidence 0.84. A cell that the vehicle saw stays known while it is on the window. The
      confidence is that of the preset when it is empty.
    - Learned ground, of this drive and of earlier ones, fuses with the sensed ground, or with the prior where nothing
      is sensed. Each ground reading goes onto it in the cycle that ends its
    stretch. What the vehicle learned shows again when the window comes back. It stays through routes, zone changes and
    resets, goes with a new map (new settings, a new elevation), and is forgotten more than 500 m from the vehicle.
    - The cells are those of a lattice that is fixed in `odom`. When a correction moves the vehicle in `map`, the ground
      that it sensed or learned stays beside it, and the snapshot moves over the lattice. The guidance turns the course
      and the pose into `odom` to check them, and the planner gets the lethal cells in `map`.
    - When the estimator starts again, `odom` is a new frame. The map then forgets what it sensed and learned, unless the
      old frame lay on `map`: the places in the new frame are not known.
    - The simulated sensors see the ground from the true pose (`ClosedLoopSimulation::odom_on_ground`), so an error of
      the position moves what they see on the planner's map, and not beside the vehicle.
  - **Route search** (`costmap/search.hpp`, `search_path`, `search_path_to_pose`): a hybrid A* on the costmap. The
    vehicle drives forward in straight steps and arcs at its tightest turning radius (`min_turning_radius`), or
    pivots in place when that radius is 0. Each move is at least a cell diagonal long and turns by whole heading bins
    (72 bins). A step costs its length × (1 + `cost_penalty` · cost / 252), with the highest footprint cost of the
    move. The footprint stays off lethal cells and off the inscribed cells around them. A path that starts on
    inscribed cells may leave them, but not come back. The heuristic is the larger of a cost-weighted 8-connected
    Dijkstra from the goal over the cells and, with a goal heading, the shortest Dubins length. Near the goal, a shot
    connects to it: with a goal heading, the shortest Dubins path (or a pivot, a line and a pivot); without one, a
    turn toward the goal and a line. The footprint cost comes from the middle of each cell and heading bin, once for
    each. That is within half a cell diagonal of the pose, inside the inscribed margin.
  - **Headings in search** (`SearchParams::holds`, `heading_check`): a cell is passable when one heading holds, but a
    path crosses it on its own heading. The search thus asks for each cell and heading bin whether the vehicle holds
    that pose. It uses the checks of the ground cost layer: tipping, drive and brakes at the crawl speed. A pose that
    does not hold counts as inscribed. `costmap.search.margin` (default 0.4) takes that share off the grip, the drive
    and the brakes in the check. The margin covers the distance that the vehicle drives off the path, and the grip that
    it did not learn yet. When no path has the margin, search tries again with none. The check does not see a turn, so
    `find_impasse` stays the check of the whole path.
  - **Route shaping** (`planning/route_shaping.*`, `shape_route`): the planner judges the route as it judges a preview.
    It searches the leg of the first impasse, from its first waypoint at the heading of the path (or the heading of
    the vehicle, for a route that starts at the vehicle) to its last waypoint at the bearing of the next leg, or the
    passable heading nearest it. The last leg of an open route arrives on any heading. The searched leg gets
    waypoints of kind `searched` about `waypoint_spacing` (1 m) apart, so that the spline stays near the searched
    poses. The planner then judges the route again. It changes each leg at most once. A route that search does not
    make traversable stays as drawn, with its own impasse. A searched waypoint counts as a suggested waypoint, and
    the waypoint log leaves it out: the log numbers only the operator's waypoints.
  - **Searched previews:** the planner shapes each route before the approval gate. Search of an append starts at
    the leg that joins it to the course. The preview gives the operator's waypoints (`drawn`) and the changed legs
    (`shaped`, each with its waypoints and the added length). The visualizer draws the route as drawn faintly under
    the searched course, and the approval panel names the changed legs. A mission route step notes them.
  - **Replan after a block** (`RouteSupervisor::replan_request`): when the guidance first finds lethal ground on its
    course, the request to the planner carries the lethal cells of the local map. The planner puts them onto its map as
    sensed ground (`add_sensed`, a layer of confidence 1 that stays until the map is built again). It then searches the
    rest of the route from the waiting place (the waypoints not yet passed there, without the searched ones), and the
    answer goes through the approval gate. The guidance finds the block as far ahead as its local map reaches, so the
    vehicle is still driving and has room to turn. A vehicle held at its stop is often too close to turn away, because
    the vehicles drive only forward. The headless report counts the replans.
  - **Learned ground** (`GripEstimator::reading`, `GroundEstimate::readings`, `GroundRecorder`,
    `costmap::LearnedGround`): the ground estimator gives what each cycle measured of the ground, with a standard
    deviation from declared tolerances (never from the simulation):
    - a slide gives the delivered grip, with the acceleration tolerance (the IMU, and g × the deviation of the grade
      that the estimate states, at least `grade_tolerance`) and `sliding_tolerance` × the value (a sliding tire gives less than its peak). When the command limits
      the delivered drive of a torque drive, the reading is the middle of the range up to the IMU drive, with the
      spread of a uniform range;
    - a slip reading on the bend of the tire curve gives its grip, with a quarter of the width of its interval;
    - grip delivered without a slide gives a least grip;
    - the road load beyond the model, once the estimator has settled (three time constants of motion without a slide),
      gives the drag, with g × the same deviation of the grade, the speed tolerance through the filter and
      `resistance_model_tolerance`. The caution of the estimator and its recovery with time are not measurements, so
      they never make a reading.
    The control runtime keeps the best reading of each kind for each stretch (0.5 m) of the drive, as multipliers of
    the vehicle's grip and rolling resistance, with the pose of the cycle that measured it. The control side sends the
    readings to the planner as a message stream, at most once a second. `LearnedGround` spreads each reading over the
    cells under the outline, with the chance that each cell is under it for the position tolerance. In one pass over a
    cell (consecutive stretch numbers), only the best reading counts. Passes fuse by the inverse of their variance.
    The confidence is spread² / (spread² + σ²), so the odds weighting of `fuse` is inverse-variance fusion. A least
    grip applies only where the map's grip is below it. The readings rebuild the touched cells of both costmaps and
    change the map version. Learned ground raises the cost of a cell, but makes nothing impassable
    (`GroundMap::for_passability`): a slide reads less than the peak of the tires, and one low reading on a slope
    would close a way that is open. A cell is lethal, a route has an impasse and a searched heading does not hold only
    when the ground without the learned sources says so. Learned ground that is better than the map can open them. The
    learned ground stays through zone changes (the planner keeps the readings) and goes with a new world.
  - **Waiting place** (`GuidanceRunner::waiting_place`, `wait_at`): a search takes from a fraction of a second to
    seconds, and an approval takes as long as the operator takes. A way around that starts where the vehicle was at the
    request is then behind the vehicle, and the way back to it can cut through a zone. So the supervisor asks for a way
    that starts at the nearest place on the course where the vehicle can stop in comfort, but not past its stop short of
    the block. The vehicle drives on to the place and waits there for the answer and the approval. It takes the way
    around when it is within 1.5 m of the place, so it need not stop when the answer is early. When the operator rejects
    the way, or there is none, the vehicle goes on to its stop short of the block. An answer for a route that the vehicle
    no longer drives is dropped. The place is a searched waypoint: it is not scored, the log leaves it out, and the next
    replan does not keep it. When the way starts at a waypoint of the operator, the vehicle comes within the waypoint
    tolerance of it first.
  - **Replan on a closed course:** the loop goes through the waiting place, and starts there. Search of the leg that the
    vehicle is on thus starts at the place, on the heading of the course.
  - **Replan after a hold:** ground of low confidence gives no block. The speed plan then holds the vehicle at rest
    before the impasse, and the impasse monitor reports it as held after 5 s. The supervisor then asks for the
    rest of the route from the vehicle. It sends the route only when search changed a leg and the route is
    traversable, because the same route holds the vehicle again. It sends at most one route from each place
    (within 2 m), and it does not replace a route that waits for approval.
- **Reference** (`reference.hpp`, `Course::reference_from`): the points start at the projection of the measured
  position. They advance along the arc at the profiled speed. These features shape the reference:
  - **Reachable-speed ramp:** the reference speed starts at the measured speed. It ramps toward the profile at the
    available acceleration, with the drive within `drive_grip_margin` of the learned grip that the cornering and the
    pull of a side slope leave. That is the friction polygon of the controller, so the MPC follows the ramp on its
    path. A ramp past the polygon made the MPC turn off its path to free grip for the drive: a curve downhill lowers
    the side force that the tires need.
  - **Gravity floor:** where gravity exceeds the full brakes, the reference speed increases at least as fast as
    gravity forces it. The vehicle can then meet the reference on its path.
  - **Recovery governor** (`RecoveryGovernor`, used by `GuidanceRunner`): past the cross-track deadband, the
    governor scales the reference speed down toward a floor at `recovery_distance`. A vehicle that slides off its path
    (for example on ice) then slows and comes back to the path. The governor keeps whether it holds the speed at its
    floor. The impasse monitor reads that state. This is a mitigation. §16 describes
    the full fix.
  - **Rejoining path** (`Course::rejoining_reference`, `dubins.hpp`): this applies past the deadband, when the vehicle
    faces away from the nearest point of the path, and within the deadband, when the vehicle heads more than 90
    degrees from the direction of the path. The second case is a new route that starts behind the vehicle: its first
    waypoint is at the vehicle, which faces against it. The reference then follows the shortest forward path (Dubins). The
    path goes from the vehicle pose to the course point `2R + cross-track` ahead. Its turns are no tighter than R, the
    `turning_radius` of the speed profile. The reference then continues along the course. Its speed is the planned
    speed at the join, no faster than its turns allow. When the vehicle faces the path, the ordinary reference brings
    it back. R is 80% of full lock for the Ackermann (6.9 m for the F-150) and 2 m for the skid-steer.
  - **Replan within the learned grip:** each cycle, guidance replans the speeds ahead with the grip estimate of the
    controller as a ceiling. The vehicle thus corners and brakes within the grip that it felt. The window reaches as
    far as a stop from cruise speed needs. Guidance walks the window along the path, so the gravity of a descent makes
    it longer. The braking pass of the replan uses the unscaled profile, and the recovery speed scale caps the result.
    A scaled speed after a descent that the brakes cannot hold is lower than gravity takes the vehicle. The braking
    pass would then plan zero speed up to that descent, and the vehicle would stop before it for good.
  - **Replan on found ground** (`FoundGround`): the same replan reads the grip and the drag that the vehicle sensed or
    learned from the ground of the local map (`GroundMap::found_at`), in the place of those of the course. The stops and
    the stop envelopes read them too. The physics sets the speed, not the cost. The slope stays that of the course.
    - Worse ground lowers the plan. Ground that the vehicle sensed to be better raises it, up to the learned grip: the
      replan then ignores the profile of the course, except at the end of its window and of the path. The same holds past
      that ground, where the profile still gains speed from it. Better means at least 5% more grip after the rolling
      resistance.
    - Ground that the vehicle only learned to be better does not raise the plan (`better_learned_share`, default 0). The
      tires show only the least grip of the ground, and noise makes that too high: on ice of grip 0.15, the F-150 learned
      0.21, drove too fast and missed a gate.
    - Ground that the vehicle only learned to be worse does not hold it: the plan takes the nearest surface toward the
      sensed one that leaves 0.75 m/s² to move on. One false slide on a climb held the X-Maxx for good, because at rest it
      learns nothing more. The learned grip can still hold it, and recovers with time.
    - `better_ground_share`, `better_learned_share` and `worse_ground_share` of the guidance set how much of the difference
      counts. Zero for all gives the ground of the course.
    - Ground that the vehicle did not sense or learn keeps the ground of the course. Low confidence alone makes no plan
      slower.
    - The local map changes between control cycles, so a plan reads it within one cycle only, and once for each point.
  - **Shift beside the path** (`ShiftPlanner`, `guidance.shift`, on for each vehicle): a local planner for cheaper ground within
    `most_offset` of the designated path. Every `interval`, `choose_shift` finds the cheapest way over the stretch ahead
    that the local map covers, and `problem_of` checks it (a turn too tight, lethal ground at any confidence, a zone, a place
    off the map, ground that would hold the vehicle, a turn that it cannot slow for).
    - The guidance then follows a course on the shifted path (`FollowedCourse`). The reference, the stops, the blocks and the
      recovery use it. The MPC sees only the reference. Progress, waypoints and laps stay on the designated path.
    - The vehicle leaves its path only for ground that it found to be worse than its map says. Lethal ground or a zone on the
      path is no reason for a shift: the vehicle stops, and the route planner finds a way around.
    - Near a required waypoint the offset is within `waypoint_share` of the tolerance. The way back can be longer than the
      local map, so the offset is also limited by the way back to waypoints past it.
    - When the vehicle can no longer drive its shift, it goes back to its path if that is clear. If not, it keeps the shift
      and stops short of what is on it. A present shift that is only too fast stays: to give it up made the F-150 weave.
    - A new course or an appended route resets the shift.
    - The cost is that of the local costmap, with a surcharge for the heading of the path (`heading_surcharge`). A cell has
      the capability term of its best heading, so mud on a slope is cheap there: downhill, gravity carries the resistance.
    - A route can set less than the vehicle allows (`Course::most_offset`). The limit goes with the course through the
      approval, a replan and an append. `GuidanceRunner::corridor_of` gives what the operator approves.

## 9. Controller inputs: local measurements only (a hard rule)

**The MPC uses only local measurements. It holds no terrain map and no surface map.** The planner uses the map. The speed
profile of the guidance uses the terrain and the surface under the course and the ground of the local map, and gives the MPC only the reference. This is
the usual split between planner and controller.

Grade reaches the controller through the state estimate and `local_ground` (`local_ground.hpp`). Each control cycle,
the control runtime (§4) sets the terrain of the prediction models of the controller and the ground estimator to a
**constant-gradient plane**: the ground slope of the estimate. An estimate with no slope gives level ground. This is
adaptive MPC: it predicts the consequences of the present conditions. The prediction does not widen by the deviation of
the slope. `ControlRuntime::set_local_ground` can turn it
off, and the controller then predicts level ground.

A grade held constant over the horizon gives a wrong prediction over a crest, and the controller keeps driving into the
descent. The runtime thus also passes the **slope trend** of the estimate: the rate of change of the slope along the
heading. The pitch rate divided by the speed measures it. The model follows the trend only while it eases the slope
toward level, only as far as level, and only when the trend is larger than its standard deviation. Over a crest, the
climb eases. Only a map can tell how far a steepening grade continues.

The vehicle learns the surface. The ground estimator (§7) reads it from the IMU, the wheel speeds, the steering position
and the measured drive. Each reading states its standard deviation (the IMU in `base_link` through its lever arm, the
speeds, the drive), and the configured tolerances (`GroundEstimatorConfig::acceleration_tolerance`,
`speed_sensing_tolerance`, `slip_ratio_tolerance`) are the least that it assumes. It ignores a reading that the noise
can explain, and the grip readings for the planner's map use the same deviations.

## 10. Coordinate frames

`geodesy.hpp` (`MapFrame`) converts exactly between `wgs84` and `map` through ECEF: geodetic to ECEF to ENU and back,
with a fixed-point latitude iteration. Within a few km of the datum, the tangent-plane projection matches the ground to
millimeters. A datum (`datum` in `settings.json`) anchors the plane. A route never
moves the datum: `resolve_waypoints` converts each point to the map of the vehicle, so the point keeps its place on the
earth. A headless run starts at its route, so its map comes from the route (`map_of_route`). The waypoint input (`waypoint_input.*`) accepts `{"frame":"map"|"wgs84", "points":[...],
"closed":bool, "datum":[lat,lon]?}` for the HTTP API and for `--waypoints FILE`.

## 11. Closed-loop simulation harness

`ClosedLoopSimulation<Plant, Controller, Ground, Drive, Link>` (`closed_loop_simulation.hpp`) has these parts:

- The control runtime (`ControlRuntime`, §4) runs with ZOH every `control_period`, at any rate (for example 20 Hz to 1 kHz).
- The plant integrates at the physics step: the longest step that is not longer than `max_physics_dt` (10 ms) and that
  divides the control period and each delay into whole steps (`physics_step_for`, not shorter than 0.1 ms). With
  no delay, 50 ms control gives 10 ms steps, 25 ms control gives 8.33 ms steps, and 1 ms control gives 1 ms steps. A
  change of the control period during a run keeps the simulation time continuous.
- Two delays, zero by default, of which the controller is not told:
  - The sensing delay (`sensing_delay`) is the age of the measurement when the controller reads it: the sensors, their
    filters and the transport to the controller. The harness records what the sensors read at the start of each
    physics step, with its time, and the controller reads the record that is one sensing delay old. The noise of the
    reading is added when the controller reads it. Before one sensing delay has passed, the controller reads the first
    record.
  - The actuation delay (`actuation_delay`) is the time from the command to the plant that applies it: the compute
    after the read and the transport to the drive. The commands wait in a queue, in their order.
  Each delay can be shorter or longer than the control period. Without delay compensation, the tracking depends on the
  sum of the two delays. The controller's `previous_command` is the command that it issued, and `drive_command()` is
  the command that the plant applies now.
- Measurement noise is optional for position, yaw, speed, IMU, wheel speed and drive. The drive sensor is optional too
  (leave `drive_sensor_tolerance` unset).
- An IMU at a mount samples every physics step, with its noise in its own axes. The measurement path has its own copy
  of the mount pose (`SimulationConfig::imu_mount`). It turns the latest sample into the axes of `base_link` and
  removes the lever arm: `a = a_mount − α × r − ω × (ω × r)`. The yaw acceleration `α` is a filtered derivative of the
  gyro (`YawAccelerationFilter`, 0.03 s) at the IMU rate, and the lateral acceleration of the unit passes the same
  filter (`MountedImuFilter`; `LeverArmFilter` for a raw unit, all axes). Thus a change of the yaw rate leaves the
  lateral acceleration of `base_link` completely, but that acceleration is later than the gyro by
  `ImuReading::lateral_lag`. The cornering check of the grip estimator compares it with the yaw rate of the same time,
  `ω − lag·α`: without that, steering transients read as slides (the shortfall threshold is 0.15 m/s²). The
  longitudinal acceleration has no such lag, because the estimator compares it with the drive sensors, which have
  none. The controller gets the motion of `base_link`, with the deviation of each part: the filter states the
  deviation of its output for white gyro noise, σ_ω·√(2/(2 − g))/(τ + dt) with g = dt/(τ + dt) (27 σ_ω at τ = 0.03 s
  and dt = 10 ms), and the lever arm adds it to the acceleration across it (`base_link_deviations`).
- The link (`Link`, `DirectLink` by default) is direct or MAVLink (`MavlinkGuidedLink`, §6). Over MAVLink the
  autopilot streams the delayed, noisy sensor record as telemetry, the controller measures only what it parsed, and
  each setpoint goes through the actuation delay as a frame that the autopilot parses when it arrives.
- The `GuidanceRunner` (§8) of the runtime gives the reference at each control cycle, from the measured state. The guidance modes are
  `heading_speed` and `waypoints`, in the gear Park or Drive (`set_gear`). `follow_waypoints` replaces the route and
  resets the controller. `append_waypoints` adds to it and keeps the controller's plan. Both keep the learned ground.
  `reset()` forgets it.
- After each solve, the runtime tells the guidance whether the command was usable (`report_solve`, §8).
- The waypoint score (`mission()`) is a second `WaypointMission` on the same course. It follows the true state of the
  plant every physics step, and it gives the closest approach to each waypoint and pass or fail. The guidance does not
  read it. It starts again on each new course; `score_log()` keeps the scored waypoints of every route since the
  reset, with the route and index that the guidance gives each waypoint (`GuidanceRunner::course_origins`).
- The harness keeps the plant, the sensors, the sensor adapters, the delays, the link and the score.
- The recovery governor and the rejoining path (§8) apply in waypoint mode.
- **Impasse evidence** (`ImpasseMonitor`, `impasse_monitor.hpp`): in waypoint mode, the guidance runner watches the
  drive for evidence that the route cannot be made, from local measurements only. It only reports
  (`impasse_reports()`, and the headless report). It does not change the drive or pass and fail.
  - A **stall**: the reference asks for at least 0.2 m/s, but the vehicle covers less than 0.5 m along the path in
    5 s.
  - A **slide off**: the recovery governor is at its speed floor, and the cross-track error still grows by 0.5 m past
    the least error since it reached the floor.
  - **Held**: the plan asks the vehicle to stand while its route goes on, and the vehicle covers less than 0.5 m in
    5 s. The plan, not the drive, then keeps it where it is: for example, the grip that it learned is less than the
    road load ahead. Each stop gives at most one stall report and one held report.

  At the end of an open route (the end of the path reached, or within the waypoint tolerance of the final waypoint),
  and in Park, there is no stall and no held report. There the reference can still ask for speed to close a gap that is within
  tolerance.

  Each report gives the time, the distance along the path (`WaypointMission::traveled`, not wrapped on a closed
  path), the cross-track error, the grade from the IMU attitude, the learned grip and the felt resistance (the
  controller's longitudinal disturbance estimate, zero or more). Each episode reports once.
    An `ImpasseReport` holds this evidence, the progress along the course and the block ahead
    (`GuidanceStatus::blocked`), when there is one. The guidance does not judge the route.
  - **Route verdict** (`VerdictRequest`, `RouteVerdict`): `RouteSupervisor::verdict_request` asks the planner for a
    verdict on each report, one at a time, and `take_verdict` takes the answer. When the vehicle takes a new route, the
    guidance starts its reports again, and the supervisor drops the verdicts and the answer that is still to come.
    `RoutePlanner::judge` judges the rest of the course from the progress in the report, on the ground of the planner's
    map, within the learned grip, with the felt resistance added to the rolling resistance everywhere
    (`GroundCapability::learned_resistance`). The verdict names the first of the impasse on that ground
    (`Course::impasse_from`), the lethal ground or zone on the planner's map (`PlannerMap::judge`), and the block that
    the guidance reported. When the planner does not know the ground and nothing blocks the vehicle, it does not judge.
    `Supervisor` answers at once in headless runs, and `PlannerThread` answers beside its route requests in the
    visualizer. A headless run without a mission uses the supervisor for these verdicts only, so it has no replans.
    Grip alone cannot explain a stall on mud: the learned grip there climbs the grade, but the rolling resistance of
    mud, five times that of the map, does not let it.

  In the sweep, only `marginal` and `impassable` runs report evidence. Each of their verdicts names an impasse: a
  climb on mud where the vehicle stalled, and side slopes of 11 to 14% on the crater rims on ice, where the vehicle
  slid off.

`reset()` restarts an active mission and the guidance on the same course. Copy the course out before the `emplace`. An
`emplace` before the copy causes a use-after-free.

## 12. Real-time execution (timing)

The goal is bounded, deterministic controller compute. The target is a WCET of 1 ms or less, at a deterministic rate.
The worst case sets the deadline, not the average.

The timing design has these parts:

1. **Instrumentation** (`SolverDiagnostics`): it splits the assembly time from the solve time. It tracks the
   **maximum**, the mean, and the deadline misses against `MpcConfig::real_time_budget_ms`.
   The CPU time of the state estimator in each control cycle has its own line in the headless report, and is part of
   the compute WCET. It includes the prediction with each IMU reading and the replay after a late fix.
2. **A condensed QP** (`condensed_horizon.*`, `mpc_qp.*`): 60 inputs and 60 slacks at 30 steps (90 slacks for the
   skid-steer), with no states and no equality constraints. A backward pass over the steps gives the Hessian. The 960
   friction rows of two axles, and all other rows, join at most two of 151 expressions with one slack: the inputs, the
   speeds and the lateral force of each axle.
3. **An active-set solver on these rows** (`QpSolver`, `qp_solver.*`): the solver of
   [merit](https://github.com/dustingooding/merit), a dual method in Ada/SPARK. It is proven that it has no run-time errors
   and stops at its cap. It is not proven that its point is the optimum: the check of item 4 decides that for each solve.
   Only the 60 x 60 Hessian of the inputs needs a factorization, and only the 151 expressions go through it.
   - **Warm start:** the multipliers of the last solve, not shifted. Most solves then need one iteration. A cold start has
     each slack at zero. A failed solve, a rejected solution, a hold and a change of a size of the QP lead to a cold start.
   - **Cap:** `QpSettings::max_iterations`, 500. No bound on the iterations is proven, so the cap sets the worst case. At the
     cap, the point is the optimum of the limits that the solver took so far, and it breaks others. The check rejects it
     (item 4).
   - **The worst solve.** In 1699 drives, no solve came to the cap, and the longest one had 385 iterations. Most of the long
     ones come just after the start of a drive, from a cold start, or on ice.
   - **Its cost** (callgrind): a solve of 187 iterations costs 23 million instructions, and each further iteration 0.12 to
     0.14 million. So a solve at the cap costs about 60 to 75 million. This is an extrapolation. The time on the target is
     not measured.
   - **At 1 kHz,** the results hold: in the timing sweep, the check accepts every solution. Whether the solves fit into the
     period is another question. The cap does not bound them to 1 ms, so a control rate of 1 kHz needs another bound.
   - **Memory:** the first solve sizes all memory. After it, `MpcQp` and `QpSolver` allocate nothing. The reference, the
     rollout and the output of the controller still use `std::vector`.
   - **Cost** of a solve (callgrind, the first 20 s of 7 drives): 1.9 million instructions with one iteration on average, and
     at most 3.1 million with many active limits. Each further iteration costs 0.12 million on average. On the same QPs, DAQP
     takes 2.4 and 0.18 million.
4. **A check of each solution** (`QpChecker`, `qp_check.*`), on by default (`MpcConfig::qp_check`): the proven checker of
   [merit](https://github.com/dustingooding/merit) measures how far the point and the multipliers are from an optimum. An
   accepted point is within the tolerance `distance` of the optimum of a QP whose limits differ by at most `move`.
   - **A rejected solution is not used.** It counts as a failed solve: the fallback of §7 step 6 brakes gently, and failures
     without a break engage the emergency stop (§8). `is_usable(const SolverDiagnostics&)` is the one place that decides
     this, for the guidance, the reports and the visualizer. The status of the solver and the result of the check stay
     apart in `SolverDiagnostics`, so the CSV file and the visualizer show the reason.
   - **With more SQP iterations,** a rejection in a later one leaves the plan of the one before it, as a failed solve does.
     The cycle still counts as a failure.
   - **Without the check** (`qp_check.enabled` off), nothing is rejected. The switch thus also turns off this protection: the
     vehicle drives on the point at the cap, with its inputs within their hard limits.
   - `QpCheckTally` counts the results in the controller, also through a reset, and the headless report and the batch
     results show them.
   - **The curvature.** The checker needs a number below the smallest eigenvalue of the Hessian. `MpcQp` states half of the
     smaller input weight. A fixed number does not do: the turn weight of a skid-steer falls with the square of its turn
     response, to 0.005 at the least response.
   - **At the cap,** the point and the multipliers belong together, but the point breaks limits. The checker thus finds a
     large move and rejects it.
   - **Tolerances:** 1e-5 for `move` and 1e-6 for `distance`. The largest values in 1699 drives are 1.0e-7
     and 6.1e-8. At 1 kHz, the largest distance is 1.2e-8.
   - **Cost:** 1.2 to 1.5 million instructions for each control cycle, on top of the cost in item 3. It counts in the
     compute time of the controller (`check_time_ms`).
5. **Thread CPU time** (`CLOCK_THREAD_CPUTIME_ID`): the measurement excludes OS preemption.
6. **Execution environment:** the CPU **frequency** governs even the CPU time. The development host runs the
   `powersave` governor at about 1.78 of 4.55 GHz. The same work then measures about 2× slower than at boost clock.
   Normalized for frequency, both vehicle types meet the 1 ms budget (mean compute about 0.2–0.3 ms). A real guarantee needs
   a real-time **execution environment**: the `performance` governor, an isolated core, `SCHED_FIFO` and `mlockall`.
   That is a deployment task. Do not optimize against a `powersave` measurement.

These open items lower the mean or improve determinism:

- a reference, a rollout and an output with no allocation
- reports normalized for cycles or frequency.

## 13. Application layer

- **Configuration** (`src/config/`, `configuration.*`, `simulation_fields.hpp`): every setting comes from the files
  in `config/` at start-up.
  - A `describe(visitor, value)` overload lists the fields of each parameter structure once. `config::Reader` reads a
    document onto a value and changes only the stated fields; a key that names no field, or a value of the wrong type,
    is a `ConfigError` with its full path. `config::Writer` writes every field. `EnumNames<T>` maps enum values to
    names and refuses unknown names. Poses are `{ "xyz", "rpy" }` (URDF `<origin>`), inertia `{ "diagonal" }` or
    `{ "matrix" }`, infinity `"inf"`.
  - `load_configuration_document` merges `settings.json`, each file of `vehicles/`, `terrains/`, `surfaces/` and
    `scenarios/` under its stem, the `--config` overlays and the `--set` assignments, in that order (`config::merge`:
    objects merge, other values replace).
  - `resolve_vehicle` derives the controller's copies of plant values after the merge (model geometry and limits,
    MPC longitudinal limits, nominal grip, tire stiffness, axle or side layout, the Ackermann rejoin radius); a stated
    value wins. An overlay that changes the plant thus reaches the controller unless it states otherwise.
  - `settings_to_document` writes the settings back, every value stated (`--dump-config`, `GET /api/config`).
  - `vehicle_config` links only the control library: a deployed vehicle reads its controller description with it.
- **`app_settings.*`:**
  - `VehicleKind` (the dynamics type: ackermann or skid_steer), the per-vehicle
    `VehicleSetup{controller_model, plant, mpc, ground_estimator, state_estimator, speed_profile, guidance, drive}`,
    a named `Vehicle` (a label and the setup variant), and `AppSettings` (the vehicles by name, the terrain, surface and
    scenario presets, the session).
    `drive` holds the parameters of the drive interface (`SideSpeedDriveParams` for the skid-steer,
    `AckermannDriveParams` with the autopilot overrides for the Ackermann).
  - `make_simulation` returns `AnySimulation`:
    `std::variant<AckermannSimulation, GuidedAckermannSimulation, SkidSteerSimulation>`.
  - `apply_settings` pushes settings into a running simulation. `install_local_ground` sets how the controller
    and the ground estimator predict the ground.
  - This module fills the `GroundCapability` of the speed profile, which the planner and the guidance use. The control
    runtime gives the controller only the local gradient.
- **`knobs.*`:** `KnobRegistry` builds the set of live-tunable knobs for each vehicle. Shared knobs act on the active
  setup. Vehicle-specific knobs set geometry, limits, body, terrain and surface. Physical limits set both the plant and
  the MPC.
- **`scenarios.*`, `terrains.*`, `surfaces.*`:** the preset types, loaded from `config/`, and lookup by name.
- **Operator workflow** (`planning/route_gate.*`, `planning/supervisor.hpp`, `app/operator_mission.*`): the steps
  between the operator and the guidance. The control library has none of them.
  - `RouteGate` holds one pending route. A route sent with approval required waits as the pending route until the
    operator approves or rejects it; a newer route takes its place. With auto-approve the gate passes the route at
    once. A pending route does not change the vehicle's course.
  - `preview_route` gives the course that the vehicle will drive, the planner's verdict from the start of that course
    within the learned ground (`Course::impasse_from`), its length, and its time from rest (`drive_time`, empty where
    the vehicle cannot start). With the verdict of the planner map, the preview also gives the route cost (mean and
    highest). Its impasse is then the first of the course impasse and the lethal ground (`first_impasse`). A route
    that replaces the course starts at the vehicle (`replacement_waypoints`, when the vehicle is more than 1 m from
    its first point). An appended route is previewed through the waypoints that `waypoints_after_append` gives.
    The planner judges the course on the ground of its map. For the vehicle, the preview also has the course with the
    speeds of the vehicle's own speed profile (`RoutePreview::driven`).
  - `RouteSupervisor` is the control side: it makes the requests to the planner, takes the answers through the gate, and
    gives the course of the released route to the guidance (`follow_course`, `append_course`). It never waits for the
    planner, and it builds no course. When the speed profile changed after the request, the control side computes the
    speeds of the course again. It drops the answers to all requests but the last.
  - `RoutePlanner` is the planner side: it holds the planner map, and makes a searched preview from a request. It reads
    nothing of the vehicle but the request.
  - `PlannerThread` runs a `RoutePlanner` in its own thread. The newest request replaces the one that it works on, which
    ends early (`SearchParams::cancelled`). It builds its map again when the session changes (`set_world`).
  - `Supervisor` is both sides in one thread. Headless runs and missions use it, so that they give the same result each
    time.
  - `parse_operator_mission` reads a mission file (a list of steps), and `OperatorMissionRunner` runs it on a
    simulation through a `Supervisor`, before each simulation step. A step that does not wait ends when it starts. A
    wait ends when its event comes (arrived, parked, pending, or a time). A step can engage or release the emergency
  stop. A wait that has not ended when the run stops
    fails.
- **`telemetry.*`:** JSON for frame, course, knobs, terrain, surface and costmap (the grid and the nav2 value of each
  cell). It includes grade, grip, slip, lat/lon,
  solver timing and, for a speed drive, the speed setpoint. The frame carries the guidance state (gear, parked,
  arrived, route, hold, the last 60 logged waypoints), and the course and the preview carry the kind of each
  waypoint.
- **`simulation_server.*`:** a jthread simulation loop and cpp-httplib.
  - [HTTP endpoints](docs/http-api.md) lists the endpoints.
  - It starts with the circuit loaded, in Park, with approval required. Each route that the operator sends goes
    through its `RouteSupervisor` to the `PlannerThread`, and the loop takes the answer (`exchange_with_planner`), also
    while it is paused. A preset course (`/api/preset`) and a heading command go to the
    guidance at once, with no planner and no approval. A change of vehicle keeps the gear and the emergency stop.
  - A change of vehicle, terrain, surface, DEM or knobs makes the planner thread build its map again. The control loop
    does not wait for the build.
  - `POST /api/elevation` with `extend` gives the elevation of more ground around the same place (`apply_elevation`).
    The body of the vehicle moves on as it does, also in a slide, and the vehicle and the planner keep what they
    learned. The client must send the same heights where the grids overlap. `GET /api/terrain` names the area with
    elevation (`elevation_window`). It limits its heights to about 100 000, and `/api/costmap` its values to 1 million:
    a value of a larger map is the highest of a block of cells.
  - The frame carries `costmap_version`. It changes when the planner has a new map, when a block adds sensed ground and
    when learned ground changes the map, so the UI gets the costmap again only then. It also carries `planning` and
    `planner_error`.
  - `GET /api/local_costmap` gives the guidance's local map in the format of `/api/costmap`. The frame carries
    `local_costmap_version` (`MapWindowVersion`), which changes when the map moves, when its cells change, and when it
    comes or goes. The UI asks for it on a change, at most every 500 ms, while the *local map* layer shows.
  - The frame carries `sensor_set`, `sensors` (for each sensor, `available` and `on`) and `estimate` (the statuses, the
    source of the position, `wheels_aid`, the age, the standard deviations, the position with its covariance, and the
    count of rejected fixes and of resets; null before the estimator starts).
    `sensor_switches.*` makes them and applies `/api/sensors`. An unknown sensor, or one that the vehicle does not have
    now, gives 400.
  - `teleport.*` moves the vehicle to another place on the earth: it sets the datum, the elevation and an empty zone
    list, and makes a new simulation at the origin, in Park. So nothing that the vehicle learned comes along. The place
    and its elevation come in one request, because the vehicle must not stand on the ground of the old place. The
    browser loads the elevation before it sends the request.
  - It holds the `AnySimulation` variant and dispatches with `std::visit`.
  - A lock protects the simulation state. A real-time build uses a lock-free handoff.
- **`headless_runner.*`, `main.cpp`:** `vehicle_sim --help` lists the flags. A scenario or waypoint run starts in Drive
  with auto-approve. It prints the route verdict and the route cost on the planner map. Then it prints the result for
  each waypoint, the error and solve-time statistics, and the controller CPU-time breakdown with the deadline misses. A
  mission run (`--mission`) starts parked at the start of the first route, with auto-approve until a step sets it off.
  It prints each step with its time and result, and the scored waypoints of every route. It passes when every step did
  what it states and every required waypoint is within tolerance.
- **`batch_runner.*`** (`--batch`, [Batch runs](docs/batch-runs.md)) does the headless runs of a JSON list on `--jobs` threads.
  Each run merges its `set` values into the configuration document before the settings resolve, so the values that derive
  from the plant follow. The runs share nothing that changes, and the lines come in the order of the list, so the results do
  not depend on the number of jobs. A run gives a `HeadlessResult`, and its report is dropped.
- **`web/`:** plain HTML, CSS and JS, with no build step.
  - A canvas world view: shaded-relief terrain with contours, a blue/orange surface tint, the vehicle, its trail and
    its slip.
  - A costmap layer (key C), off at the start: the planner map at one image pixel for each cell, drawn with no
    smoothing. Graded cost is yellow to red with an alpha that follows the square root of the cost. Inscribed cells
    are dark red, lethal cells magenta and unknown cells grey.
  - The real elevation reaches past the route and the vehicle. The UI loads it before it sends a route, and again when
    the vehicle comes within 80 m of its edge. The samples are at multiples of 5 m from the datum, so that the heights
    agree where two windows overlap. An area is at most 10 km long. Past its edge, the ground keeps the height
    of the edge.
  - The zones and their editor (`zones.js`): a panel over the map and not a mode tab, because the tabs send commands to
    the vehicle. An edit is a draft in the browser until Save, which sends the whole list. An edit of a zone is refused
    when the list changed since it started. The server checks the polygons.
  - A driver HUD (`hud.js`, SVG): steering wheel, brake and gas bars, speedometer and warning lamps. It shows the
    actuators, with the command as ghost marks. The pedals show the drive or brake that the actuators apply
    (`applied_drive` in the frame), not the tire force on the ground.
  - Strip charts with a shared hover, a coordinate-entry panel, and live knobs.
  - The sensor panel (`sensors.js`): the sensor set, a switch for each sensor, and the state of the estimate. The world
    view shows the estimate as a cross with the ellipse of two standard deviations. The visualizer starts with the set
    `visualizer_sensor_set` (`rtk`), and a headless run with `sensor_set` (`perfect`).
  - The operator controls. Actions are raised buttons with verb labels; states are flat upper-case badges with
    adjective labels, so the two do not look alike. Actions: E-STOP (red, key Esc from anywhere), Release E-STOP (a
    separate button, shown only while latched, so a second click on E-STOP never releases it), Park (key P), Drive
    (key G; disabled while latched). The vehicle state badge reads e-stopped, stopping, parked, driving, holding or
    arrived, with the route number. Replace or append for each route sent, auto-approve, and an approval panel with
    the verdict, length, time from rest and route cost (Approve, key A; Edit; Reject).
    The pending route shows dashed, with a cross at an impasse. Suggested waypoints show as small hollow marks;
    shift-click toggles the kind of a drawn point, and a typed line takes `suggested` after the point. The HUD shows
    the gear, an ARRIVED lamp and an E-STOPPED lamp.
  - Palette: #338ced actual, #e76624 target, #00a888 command. Status colors are good, warning and critical. Surfaces
    are dark.

## 14. Testing philosophy

The project uses TDD: red, green, refactor. Use only Catch2 **plain** `TEST_CASE`s, with one behavior per case. Do not
use Gherkin, SCENARIO or nested SECTIONs. Tests validate behavior, not implementation. When a test passes on the first
write, a **mutation check** confirms that it discriminates: disable the feature and see the test fail. Build and run
under `gcc-release` and `gcc-asan` (ASan and UBSan). The suite has these levels:

- unit tests for each module
- closed-loop acceptance tests
- a timing-rate double that verifies the control schedule.

Each headless drive has labels for its vehicle, its plant and its objective, so CTest can select, for
example, the drives of the F-150 on MuJoCo (see `docs/development.md`).

The **headless sweep** (`ctest --preset=gcc-release-sweep`) runs each combination of vehicle, scenario, terrain and
surface in `tests/sweep_expectations.txt`. These are all combinations but those with `cliffs`, which has only the dry
`circuit`. Nine more runs have noisy sensors. A run of a closed course ends after one lap and the first two waypoints
of the next. The **quick sample** (`ctest --preset=gcc-release-quick`, label `quick`) runs each vehicle on every
scenario, terrain and surface once, from both sweeps: use it between slices, and the full sweeps before a slice ends
and before a push. Each combination has one of these expectations:

- `pass`: the planner judges the route traversable, and the vehicle completes the mission. A `pass` that fails is a
  controller bug. Do not rewrite the expectation.
- `impassable`: the planner judges the route impassable.
- `marginal`: the planner judges the route traversable, but the drive needs about all of the grip margin. Examples are
  a long climb on mud, a side slope steeper than the grip, and a climb beyond the drive from a crawl. The sweep runs
  these but does not judge them. The impasse check must first learn to judge such routes (§16).

The sweep also runs the direct rows of the quick sample on **realistic sensors**, where the state estimator closes the
loop: with `rtk` and `rtk_degraded`, and with `rtk` on a vehicle that differs from what its controller, planner and
estimator know. The overlays `vehicle_heavier.json` and `vehicle_lighter.json` state the differences in `actual_plant`:
10% of mass, 15% of tire stiffness, 20% of actuator lag, 25 to 35% of rolling resistance, and the center of mass. The
rows on flat, dry ground with `rtk` are in the quick sample. Of the 164 rows, 163 must pass. The heavier
Warthog on mud is marginal: it needs more force to roll than the grip margin allows.

The **operator missions** (label `mission`, in the default test preset) run the files in `tests/missions/` headless
with `--mission`: two routes in turn, a route that starts behind the vehicle, an append before arrival, Park while
moving and then Drive, the gate (a route rejected, then a corrected one approved), breadcrumbs (suggested points,
one of them too tight to pass near), and the emergency stop (at speed, then released and driven to arrival). Each runs for the F-150, the Warthog and the X-Maxx on flat, dry ground. The holds
in Park on a climb and a descent run on the incline. The impassable verdict in the gate runs for the F-150 only: the
Warthog pivots and the X-Maxx turns tightly enough for that route. A mission passes on `-> PASS`.

The **drives on MuJoCo** (`--plant mujoco`, label `mujoco`) are part of the missions and of the sweep. The X-Maxx drives
five missions and four sweep combinations, each direct and guided, one drive on ice and one with `rtk`. The F-150 drives
four missions and four combinations. All these sweep drives are in the quick sample. A rollover, in the unit tests, must
end the run as FAIL. The drives are few and have no exact numbers, because a new version of MuJoCo can change the last
digits. The full sweeps run on the built-in plant.

The **timing sweep** (`ctest --preset=gcc-release-timing`) runs six routes (the F-150 and the Warthog on s_curve flat
dry and slalom rolling_hills wet; the F-150 on figure_eight flat wet, as it cannot make the hairpins; the Warthog on
hairpins flat wet) at control rates of 20, 50, 100, 250 and 1000 Hz, with no actuation
delay, an actuation delay of one control period and one of 50 ms. Each run must finish its course
(`tests/timing_expectations.txt`). Each run writes a summary row (`--summary`), and the `timing_table` target collects
the rows into `tests/timing_table.md` in the build directory.

The **guided sweep** (`ctest --preset=gcc-release-guided`) runs the X-Maxx behind the autopilot
(`--drive guided`, `tests/guided_expectations.txt`), over MAVLink, on all combinations but those with `cliffs`. On the
same combinations, direct drive: 131 of 180 pass, 47 impassable, 2
marginal. Guided over MAVLink: 117 pass, 47 impassable, 16 marginal. The marginal direct-drive runs are marginal
behind the autopilot too, except hairpins ridge ice_patches. The others come from two costs of guided mode that the
controller cannot reach:

- Wheel spin on ice (12 runs): the autopilot has no traction control, its I term winds up while the wheels spin, and
  the spinning wheels go on pushing after the setpoint falls below the ground speed. The truck overruns the plan.
- Load on mud (3 runs): the autopilot does not know the grade or the rolling resistance of mud (about 1.2 m/s²), so
  its slow I term carries the load. The truck lags the plan, then overruns it and slides off, or stalls on a 7 to 10%
  climb. Direct drive gives the controller the measured grade and the learned load.

One more run on mud (s_curve rolling_hills) is marginal by time. The truck stops on a climb near the limit of its grip
until the learned grip recovers, and it completes the route in 96 to 144 s against the run's 120 s.

Where the autopilot has grip and no load to carry, guided mode tracks the path almost as well as direct drive: on flat
dry ground the truck runs all five courses with a largest lateral error of 0.03 to 0.28 m behind the autopilot,
against 0.01 to 0.10 m direct. The speed error is larger, because the autopilot closes the speed loop with no
knowledge of the plan's acceleration beyond the lead. The companion's compute for the link is small: it parses and
encodes in about 0.02 ms per cycle, a small part of the control cycle.

## 15. Decision log (the non-obvious calls)

This section records why the design is as it is, and which approaches it replaced.

- **One 4-state, 2-input form for both vehicle types.** Each type gives its own meaning to `turn`. One QP serves two
  models.
- **Our own navigation filter.** The open-source filter FusionCore was measured against `estimation::StateEstimator` on
  recorded drives. Ours is more accurate, states its uncertainty correctly on dry ground, and shows the wheel slip. The
  results and their limits are in [docs/filter-comparison.md](docs/filter-comparison.md). The use of the wheel speed in
  a GNSS outage comes from FusionCore.
- **Concepts, not inheritance.** Dispatch is at compile time, with no virtual call in the hot loop. `MotionModel` is
  checked at the type level. A new vehicle touches no QP code.
- **A capability of a plant has a name, and each plant asserts what it has.** With an unnamed check for a method, a
  method with a new name compiles, and the simulation then drops that sensor with no message.
- **The drive tells whether a vehicle is speed-driven, not its file.** A skid-steer file without the key drove its sides
  at a speed, while its ground estimator took the drive for a torque.
- **Grade from feedforward, friction learned.** The IMU measures the grade. The grip comes from slides and from the
  slip of the wheels. The plan stays within the learned grip.
- **Grip from the slip, not only from slides.** A slide shows only the sliding grip, and only after the fact. The bend
  of the brush curve shows the peak grip while the tires still grip.
- **Measurements carry their uncertainty.** The drive comes from the best source that the vehicle has, with its
  tolerance. An inferred drive has an unbounded tolerance, so the estimator never acts on a reading that it can
  explain. An earlier inferred drive put the learned mud load into the slip, and the grip estimate dropped falsely.
- **Plants have no driver aids.** The plants model neither TCS nor ABS. The controller manages the grip itself.
- **Grip as a velocity constraint, not slip angles.** The two-axle body keeps the no-slip-angle choice of the point
  mass: a gripping axle has no lateral velocity, and the rigid-body solve finds the force for it. This stays exact and
  stable at rest and at `dt = 0.01`. It has no linear-range understeer gradient; understeer starts only when an axle
  saturates.
- **An allowance for slip angles, not a higher slide threshold.** On MuJoCo the X-Maxx has slip angles, and the estimator
  took normal cornering on dry ground for a slide. A higher `shortfall_threshold` or `steering_model_tolerance` grows
  with neither the side force nor the speed, and it finds a slide on ice later everywhere. The allowance grows with the
  measured force, which is small on ice.
- **Geometry as frames.** The center of mass, the inertia, the IMU and the axle contacts are poses in `base_link`. The
  plant derives lever arms and heights from them, so a payload is a pose and a mass, not new scalars.
- **The IMU at its real mount, corrected in the measurement path.** An IMU never sits at `base_link` or the center of
  mass. Uncorrected, a mount 1.2 m ahead of the rear axle reads steering transients as slides, and six Ackermann
  closed-loop tests failed. The controller stays unchanged: it gets the motion of `base_link`.
- **The wheel-speed signal along the body.** Raw steered wheel speeds read as slip in every tight turn and drove the
  learned grip toward zero.
- **The plan allows for the controller's lag.** The drive cannot swing to braking instantly, so the plan starts
  braking early enough for the swing. The controller predicts the grade trend only toward level.
- **Rate cost relative to the imposed feedforward.** A rate cost on the full input damps grade and curvature
  compensation as if it were jerk.
- **Soft speed bounds and soft coupled limits.** Hard versions become infeasible on steep or slick ground near a stop.
- **A 16-sided friction polygon.** An octagon loses up to 8% in combined directions. That loss stalled a climb across
  a side slope.
- **A reachable-speed ramp in the reference.** An earlier reference asked for the profiled speed at once. The MPC then
  detoured across slopes to gain speed faster, with its own terrain model.
- **A gravity floor in the reference.** Where gravity exceeds the full brakes, a slower reference is one the vehicle
  can meet only by a turn across the slope to shed speed. A lowered speed scale or a replan for the learned grip asked
  for such a reference.
- **The speed scale outside the braking pass of the replan.** With the scale in the pass, the skid-steer hairpins on
  steep_hill stopped for good before a descent steeper than the brakes, after a slide at the crest.
- **The approval gate in the app layer, not in guidance.** The guidance follows only what it is given. Approval,
  previews and scripted missions are the operator's steps, and a vehicle runtime can have its own. A pending route
  thus never changes the reference.
- **Park stops with the MPC, then holds without a QP.** A zero-speed MPC reference let the F-150 creep: about 1 cm/s
  uphill, where the linear speed model balanced gravity with drive, and 3 to 9 cm/s downhill, where the plant released
  its brakes at rest. Once stopped, the hold gives the full service brake, and the plant keeps its brakes applied at
  rest.
- **One stopping reference, two kinds.** The comfortable and the urgent stop differ only in the cap, the brake margin
  and the grip margin. Park uses the comfortable stop, unless a zone or lethal ground ahead needs more.
- **Rejoin forward along a Dubins path, only when facing away.** An earlier reference started at the nearest point of
  the path. For a vehicle facing away, it led the vehicle further off. The MPC found it cheapest to hold still, and the
  vehicle never moved. With the Dubins path, the controller is unchanged and still tracks a reference. Guidance gives it
  a reference that it can reach by driving forward. The Dubins path is not used for every cross-track error. Its
  full-lock arcs brake a vehicle that is only wide of its line, so guidance uses it only where the ordinary reference
  fails.
- **The grade trend only toward level.** An earlier version also extrapolated a steepening grade. The skid-steer then
  swerved around a hill that it could not climb, because the predicted wall made a turn away cheaper.
- **The control cycle in the control library, not in the simulation.** The harness once owned the order of the guidance,
  the controller and the drive interface, so a vehicle could not run it without the simulator. A callback in the harness
  gave the controller its local ground. That step is now a part of the cycle, so a vehicle cannot leave it out.
- **The controller holds no map.** It gets only the current local gradient. The planner has the map. This is adaptive
  MPC.
- **Two contacts for each side, not a fitted scrub moment.** A lateral constraint at one point per side lets the
  body yaw for free. Two contacts per side, at a quarter of the patch length from its middle, give the scrub moment
  `μN·L/4` of a uniform pressure, and the scrub then comes from the same friction circle as the drive. The slip angle
  of a rolling side is necessary: with rigid lateral constraints, a small side speed difference at speed gave no
  yaw at all. The controller read that as understeer and dropped its grip estimate to the delivered acceleration.
- **One friction polygon for the sides in the prediction, not one per side.** Per-side rows in the QP gave 20
  sweep failures against 10 without them. On mud, holding speed takes most of the margin of the outer side, so the
  rows stopped the turn while the plant still turned by sliding. The scrub moment also steps at a yaw rate of zero, so
  a linearization of it in the yaw rate fails at low speed. The side layout reads the grip instead.
- **A side at its grip pays only the scrub of the other side.** The side that drives at its grip slides along its
  length, and its own scrub goes nearly to zero. With this, the model's mud limit (κ ≈ 0.07–0.08) matches the plant
  (0.07–0.085).
- **A speed-driven grip reading for sides.** Sides that hold a speed push past the commanded drive while they spin.
  A reading clamped to the command locked the learned grip low on ice.
- **The speed loop of the sides on the controller side, not in the plant.** The plant added up the commanded drive
  less the true road load into its speed setpoint, and kept the setpoint within 1.0 m/s of the ground speed. That was
  a hidden slip limiter (a traction control and an ABS) and a use of ground truth in the drive. `SideSpeedDrive` now
  holds the setpoint and its windup limit against the measured ground speed. The plant sides spin as far as the
  command tells them. Skid-steer sweep failures went from 12 to 6.
- **Shared motor power.** With half of the power for each motor, the outer side on mud reached its power limit in a
  3 m/s bend, and the vehicle could not turn. One engine or one DC bus feeds both motors, so a side that brakes gives
  its power to the other.
- **The load from the drive sensor for a speed drive.** With the speed loop on the controller side, the speed follows
  the plan whatever the load. The disturbance estimator then learned no mud load, the grip reading added too little
  road load, and the learned grip fell until the plan stopped the vehicle.
- **The grip of a skid-steer from the halves of the patches, with a drive sensor on each side.** The side model
  (`hardest_side_force`) took the scrub from the assumed grip. Against the plant, it read up to 40% low in light
  turns on ice, 13% high in hard turns, and 2 to 3 times low on dry ground. The total forces cannot show the scrub,
  because the drive difference and the scrub cancel in the yaw moment. The drive of each side shows it.
- **A learned turn response in the controller.** On mud the sides commanded up to 1.5 rad/s and the body turned at
  0.02 to 0.08 rad/s, while the MPC predicted the commanded turn. The controller now learns the response from the gyro.
  The first estimator read a yaw reversal on ice as no response and clipped the overshoot, so it fell to 0.2 on ice.
  The larger commands then gave larger overshoots. It now skips the reversal and takes the overshoot. Sweep: 357 to
  358 of 360 (the slalom on flat mud passes).
- **A calibrated drive, not a turn efficiency.** `turn_efficiency` scaled the yaw rate of the body: the plant moved
  less than its sides asked, with no force cost. The track width multiplier is a calibration in the drive. The
  sides really run further apart, and the scrub stays in the physics, so it changes with the ground.
- **A condensed QP with an active-set solver, not a sparse QP with OSQP.** The solver finds the optimum of each QP, where
  OSQP stopped at a tolerance of 1e-4, or at its cap in 3% of the solves. It costs about a tenth of the instructions on two
  axles (§12). `tests/sparse_mpc_reference.*` keeps the sparse QP with OSQP as the reference: the plans agree.
- **A rejected solution leads to the gentle braking, not to a second solve or to the last accepted plan.** A solve that
  continues after the cap is the same as a higher cap, so the cap is high enough for all known QPs (§12), and only one path
  handles a solver without an answer. The last accepted plan does not know the present state or the present ground.
- **Explicit slacks, not a penalty for each soft row.** The MPC has one slack for all rows of a step. With the soft limits
  of DAQP, which have a penalty for each row, a solve needed up to 1625 iterations while limits broke, and one solve ended
  at a wrong point that DAQP called optimal.
- **The solver of merit, not DAQP.** It costs about a fifth fewer instructions on the same QPs (§12). It is proven that it
  has no run-time errors and stops at its cap, and at the cap its point and multipliers belong together. The two solvers
  give the same plans up to rounding. Some drives on ice and mud amplify rounding: their errors change as much after a
  change of a weight by one part in 1e8. DAQP stays in the tests as the reference (`tests/daqp_reference.*`), without its
  relaxed floating-point flags (`FASTER_MATH`), so that the order of each sum is that of the source on every compiler.
- **A heading command holds its heading also where the vehicle cannot climb.** The predicted speed goes below zero there, and
  the slack of `v ≥ 0` weighs more than the heading. A plan can lower that slack with a turn: across the slope the grade is
  less, and with `v < 0` a turn seems to take the side pull of the slope off the tires. The two rules of §7 remove both. Before
  them, the Warthog turned 1.3 rad away before a hill 2 cm beside its line, and the X-Maxx 1.8 rad; a hill exactly ahead hid
  it. Now it is 0.01 and 0.08 rad.
- **The guided drive leads the plan, and the autopilot loops are tuned, not left at the ArduRover defaults.** With the
  speed setpoint one plan step ahead, the speed error that the autopilot sees is at most a·0.1 s, and it brakes for a
  bend with about a fifth of the planned deceleration. With the default gains it cannot turn at a crawl, because a
  yaw-rate setpoint asks for little there and the steering loop of the plant has no speed scaling. Default gains: 59 of 180 guided
  runs pass. Tuned gains and leads: 163 of 180; with either one alone, slalom and hairpins on flat dry ground fail.
- **The speed setpoint in guided mode is never below zero.** The prediction of a truck that waits on a climb rolls back,
  and 2214 of 233 212 setpoints of the guided sweep were below zero, by up to 0.3 m/s. The simulated truck only braked
  harder. A real rover would drive backward. With the limit, 40 of the 180 guided drives change. No expectation changes.
- **The command gate latches its stop, and does not use the measured speed.** An invalid or old command comes from a fault
  of the software, so the vehicle must not start again by itself. A measured speed that is wrongly zero would make the
  gate brake hard. The limit of the change of the yaw rate (15 rad/s²) is above the largest of the guided sweep (12.3).
- **The direct gate uses the measured speed, but only to brake harder.** Without it, a truck on a steep descent gains speed
  until the time of the planned stop is over. If the stop followed the measured speed in both directions, a speed that is wrongly zero
  would end it or apply the full brakes at speed.
- **The wheels turn to straight in the stop of the direct gate.** That leaves more of the grip to the brakes. The price is
  that the vehicle leaves its curve, and the gate does not know what is beside the path.
- **A sensing delay and an actuation delay, not one loop delay.** A real vehicle has both: its sensors and their filters
  give a measurement that is old when the controller reads it, and its command reaches the drive later. Without delay
  compensation the tracking depends only on their sum. Delay compensation must know which part is which: it predicts
  the measured state forward over the age of the measurement and the actuation delay, with the commands that are
  already in flight.
- **Each observation carries the time of its estimate.** `StateEstimate::valid_at` in
  `ControlRequest` and `GuidanceObservation` gives the time that the estimate is for. The guidance times the
  waypoints, the arrival dwell and the impasse evidence from it: with the time of the cycle and a sensing delay of
  0.2 s, it timed a waypoint at 3.5 s against a true 3.26 s. The runtime does not compare that time with its clock, because
  a constant delay is no fault. It checks that the time moves on (§4).
- **A lost position is a comfortable stop, and a lost speed or heading an emergency stop.** Without fixes the wheels and
  the gyro still carry the vehicle well: in 45 s without GNSS on `rtk` the error stayed below 1 m. Without the speed or
  the heading, nothing shows where the vehicle goes in the next second. The first stop ends when fixes come back. The
  second is latched, because an operator must see why the estimate failed.
- **A fault in an input of a safety decision counts as the worse case.** The decisions were in C++ first, and a
  comparison with a NaN is false there. So a filter with a NaN and the status `aligned` was no failure, and the vehicle
  stopped although its backup worked. A NaN of the clock stopped the count of the 0.3 s, and a NaN in the covariance
  read as a deviation of zero. The contracts state each of these as a failure. In the sweeps, the decisions are the same
  as before.
- **The vehicle learns the ground beside the controller, not in it.** The guidance, the controller and the planner's map
  all use what the vehicle learned. One `GroundEstimator` thus gives one `GroundEstimate` to all of them, and another
  controller can use it. The limits and the axle layout have one place in the configuration, the `mpc` section,
  because the estimator and the QP must agree on them.
- **The least delay of a source gives its clock, not the average delay.** Jitter only makes a sample later, so the least
  difference of arrival and stamp does not move with it, and an average does. The cost: one-way data cannot show the
  least latency itself, so each source declares it.
- **The slow error of the GNSS position is a state of the filter.** The error of a fix stays for a minute or more. A
  filter that takes each fix as independent states a covariance that goes to zero, and each consumer trusts it. With
  the state, the position is never more certain than the slow error of the kind of fix.
- **The covariance of the filter has a test of its own.** Over 100 simulated drives with random errors, the mean of the
  squared error over its covariance must be in its chi-squared range. It holds on drives with bends and speed changes,
  up to 180 s.
- **A late reading goes in at its own time, not at its arrival.** The result is then the same, bit for bit, as if each
  reading had come in time, and a test compares them. The cost is the replay of the readings after it. The number of
  readings that the filter keeps bounds the replay.
- **The heading needs a reading of its own on a straight and at rest.** There GNSS does not show the heading, but the
  noise makes it look known: the covariance states 0.08 rad after 60 s for an error of 0.37 rad. Three forms of the
  error (in the axes of the vehicle, in the map frame, and invariant) and a smoothed acceleration gave the same result.
  With exact readings the covariance is right in all of them. The simplest form, in the map frame, stays. The readings
  of wheels with no side slip and of a vehicle that stands still make the covariance true for 60 s of each.
- **At standstill only the compass changes the heading of the filter.** A vehicle that does not move cannot show its
  heading, but the noise of the standstill readings made it more certain: 0.027 rad stated for an error of 0.045 rad
  after 180 s. The gain of all the other readings for the heading is zero there. The form of the covariance update is
  true for any gain, so the covariance stays true.
- **The filter has one state for the scale factors of the IMU, that of the gyro in a turn, and noise for the others.**
  Its error adds up over turns to one side. As noise, the heading error of a vehicle that circles for 50 s without fixes
  was 2.4 times what the filter stated. For the others, an error of 0.5% keeps its sign through a bend, so white noise
  of the size of the sensor's does not cover it: the speed error of the F-150 on `rtk` was 1.7 times its covariance. The
  noise of a maneuver of 2 s covers it, and states a somewhat large heading error.
- **The wheels state more side slip with more side force.** The IMU reads that force, from a bend and from a side slope.
  The skid-steer creeps down a side slope, and with a deviation from the bend alone its heading was 0.01 rad off. It
  also slips twice as much as the trucks for the same force (`side_slip`), because its tires scrub in a turn. Along the
  vehicle its sides slip by 2.4% in a slalom on ice, and the tires of the trucks by less than 1% (`wheel_slip`).
- **The IMU, the GNSS antenna and the compass read one true motion of the body** (`sim::BodyMotion`): the pose of the
  body on the ground, tilted on its suspension. The IMU then feels the curve of the ground, and the antenna leans with
  the vehicle, as on a real vehicle. A filter in three dimensions needs readings that agree. The compass reads where the
  nose points, which on ground that slopes along and across is up to 0.0135 rad from the yaw of the plant. The truth
  provider keeps the yaw of the plant.
- **The brakes of a vehicle at rest do not turn the compass.** They hold it with no motor current.
- **The slope comes from the attitude and the movement together.** The nose dives under the brakes, and the attitude
  alone reads this as a descent, so the controller brakes more. The velocity does not show the dive, but at a crawl it
  shows no slope. The filter gives the errors of both, and they are not independent, so the estimate uses their joint
  covariance.
- **The slope trend comes from the gyro, not from the change of the slope estimate.** Each fix steps the slope a
  little, and a step over a short time looks like a crest.
- **The start of the filter is much less certain than its readings, which the filter then uses again.** A start as
  certain as the readings hides that the error of the heading is the bias of the compass, and that the error of the
  tilt is the bias of the accelerometer. From a wide start, the corrections find these relations.
- **The learned grip rises only as far as the ground has shown.** It rose with time alone. On perfect sensors the slip
  of the wheels then stopped it, but the noise of real sensors hides this slip. The grip of the F-150 on ice (1.3 m/s²)
  rose to 2.2 m/s² in 40 s, and the truck slid 2 to 25 m off the path in 11 of 14 runs. With the headroom, the earlier
  detection of wheels that spin and the deeper cut of their drive, 102 of 105 runs with other noise pass, and the
  largest error is 5.5 m. The ceiling before the first slide is a compromise: at 2.0 m/s² the truck is too slow down
  the 20% slope of the crater, and at 2.2 m/s² 6 of 45 runs on ice fail. The cost is a slower lap on dry ground (72.5 s
  in place of 71.6 s). The Warthog does not use the headroom: it scrubs its tires in turns with a force that the IMU
  does not show, so its proven grip is too low, and it stalled on mud. The X-Maxx does not use it either: it holds the
  path on ice within 0.5 m without it, and in guided mode the autopilot ramps the drive so slowly that the truck proves
  little grip, so 17 of the 180 guided rows failed with these settings. The Warthog does use the cut and the quick
  return after a slide: without them it slid into a keep-out zone beside its way around on ice in 5 of 84 runs, and
  with them in none of 60.
- **The state estimator closes the loop on sensors that are not perfect.** Over 45 quick rows and 3 noise seeds it
  passes 133 of 135 on `rtk` (88 with the latest-value adapter), 133 on `rtk_degraded` (78) and 35 on `low_cost` (21).
  The rows that failed on the RTK sets were the F-150 on ice, before the headroom. On `low_cost` the position of the
  receiver is off by more than the courses allow. Perfect sensors and guided mode do not use it.
- **The wheels aid the speed only in a GNSS outage.** While fixes come, the difference between the wheel speed and the
  estimate is the slip, which shows the grip, so the wheels must not move the estimate. In an outage of 30 s on dry
  ground, they lower the speed error from 0.08-0.25 to 0.02-0.05 m/s. The slip of tires that grip is a state, because as
  white noise it made the filter four times too certain on hills. The filter waits for 3 s after a slide, because on
  ice the tires slip much between two slides too. In a slide an outage is as before, and the filter is then too certain.
- **The wheel speed states its scale error, and the slip reading allows for it.** The tire radius is known to 2%, and a
  light drive slips the tires by a tenth of that. Against the accurate speed of the filter, a wheel that read 1.3% fast
  showed a grip of 0.4 m/s² on dry ground, and the vehicle stopped.
- **The vehicle stands still only while its command holds it.** From the sensors alone, a crawl of 0.1 m/s on mud read
  as standstill. The filter then stated 0.02 ± 0.007 m/s, and the wheels seemed to spin.
  - Without fixes, the vehicle stands still only after a second in which the command holds it, the wheels do not turn and
    the estimate shows no speed. A vehicle that brakes steadily from 0.15 m/s reads as at rest too. The zero speed then
    moved the position by 2 m. When the last fix counted without a limit of its age, a vehicle at rest never stood
    still, and its stated deviation grew to 8 m in 20 s.
- **The specific force goes through the filter of the angular acceleration.** The sway of the body then leaves the IMU
  reading in phase. Without this, the sway of the X-Maxx read as a slide on flat dry ground.
- **The ground estimate updates before the guidance.** The guidance then brakes and slows within the grip of the same
  measurement as the controller. With the estimate of the cycle before, a vehicle at 6 m/s that first measured ice
  (1 m/s²) got a stop reference of 5.2 m/s² for one cycle. The change moves 139 of 176 comparison runs, most a little.
  On perfect sensors no run changes its outcome. On `rtk` the outcomes change only within the spread of the noise seed.
- **A new route keeps the learned ground.** The vehicle is still on the same ground. When a new route forgot it, a
  vehicle that had learned ice (1.1 m/s²) planned its next route, also a way around, with the initial grip of
  1.5 m/s².
- **The autopilot plant follows the loops of ArduRover, not an ideal first-order response.** An ideal response hides
  what guided mode costs: the rate and acceleration limits, a steering loop that is slow at a crawl, an I term that
  carries the grade load and winds up in wheel spin, and a speed setpoint that is the only way to brake. The default
  gains are the start values for system identification on the real vehicle.
- **Guided mode goes over MAVLink, with the real messages and rates and no transport.** The messages are those that
  ArduRover's guided mode takes and that a companion computer reads, at the rates that a stock ArduRover can send (IMU
  and attitude at 40 Hz: 0.8 of its 50 Hz loop). The cost of guided mode then includes what the link takes away: a 40 Hz
  IMU in whole mG, no steering angle and no drive sensor. A UDP or serial transport adds only a delay, which the harness
  already models. Direct drive keeps its own sensors: MAVLink is a cost of the autopilot, not of the controller. The
  stream rate decides some guided runs: at 50 Hz (a rate that the loop of a stock ArduRover cannot give) and at 40 Hz,
  different runs on the figure-eight over rolling hills miss a waypoint. A faster stream needs a faster loop, which
  ArduPilot reserves for developers.
- **The RC-scale vehicle is the user's truck, on the full-size courses.** The X-Maxx takes the published Traxxas
  specifications, not the RoboRacer (F1TENTH) parameters: the RoboRacer car is a 1/10 on-road car, a third of the mass
  of the truck. The courses keep their size, so every result compares directly with the full-size vehicles; the truck has a lower
  cruise speed and a tighter guidance. A course scaled to the test area of the truck can come with deployment.
- **Separate dependency directories for each preset.** A shared directory let the presets overwrite the OSQP build of
  each other. A release build could then link a `-O0` solver.
- **Instrument before optimizing, and measure the tail in CPU time.** The first two guesses about the slow millisecond
  were both wrong. The ADMM iteration count set the tail, not the assembly or the factorization. Wall-clock WCET
  changed by about 2× from run to run for identical work, because of OS preemption. CPU frequency also distorted the
  measurement (§12).

## 16. Roadmap and deferred work

- **More emergency stop triggers:** the operator and failed solves engage the latch. A lost operator link (a
  heartbeat with a timeout) and a lost autopilot heartbeat are to use it too.
- **Bumper strike and tipping in motion:** the tipping check is static, on a plane. At a sharp change of slope, the
  bumper or the belly can strike the ground before the wheels reach it. The approach, departure and breakover angles
  set this.
  The check needs the heights of the body, which the outline does not hold. A turn on a side slope tips the vehicle
  sooner (the rollover item of the fidelity plan).
- **Turn-around onto a route behind the vehicle:** the rejoin within the deadband turns the vehicle around, but the
  reference changes between the rejoining path and the course as the heading crosses 90 degrees, so the turn wanders
  before it settles. During it, the impasse monitor gives a false slide-off report (report only).

- **Learned grip while the plan holds the vehicle:** after a slip reading sets the caution, only delivered acceleration
  or a new reading raises it. While the plan holds the vehicle at a climb beyond the learned grip, neither comes, and
  the vehicle stays held (X-Maxx circuit crater ice and hairpins ridge ice_patches). A bounded probe, started by
  guidance and limited to the grip that the route ahead needs, is planned.
- **Drive spin on a climb on ice:** on the crater climb, the drive spins the wheels of both axles, and the vehicle
  crawls.
- **Contact fidelity, continued:** per-wheel Ackermann contacts with roll load transfer and axle differentials (split
  μ, one wheel spinning on an open axle).
- **Skid-steer on ice:** the slalom and the hairpins on flat ice miss gates by 1.1 to 1.3 m. The sweep marks them
  `marginal`. The learned grip (1.20 to 1.30 against 1.32 m/s²) and the learned turn response (about 0.93) are near
  the true values. In each yaw reversal the body lags the commanded turn by about a second (a 63% rise in 1.2 s at
  2.5 m/s, against 0.15 s on dry ground) and slides sideways by up to 0.25 rad. Holding speed on ice takes 0.59 of the
  1.32 m/s² of grip, and the plan accelerates out of each gate during the reversal. A plan acceleration of 0.3 m/s²
  passes both runs. The slalom on incline ice passes its gates within 0.23 m, but the same lag slows it: it closes its
  lap at about 120.3 s, at the limit of the 120 s run. The sweep marks it `marginal` too. These did not fix it:
  - a grip limit for each side in the MPC: a speed drive applies the force that holds the planned speed, so a limit
    on the drive command does not limit the side force (sweep 346 of 360, mean solve 1.7 ms),
  - the scrub of the turn in the drive limit of the profile: the scrub is near zero at the inflection of the path,
    where the body still reverses, and a turn on mud then leaves no acceleration from rest,
  - a learned yaw acceleration limit on the turn rate: the body also lags a slower command.
  A model of the yaw-rate lag and the side slip in the prediction (two more states) is the next candidate.
- **Skid-steer turn on mud and ice:** the controller model is a unicycle. The yaw rate is the commanded turn, and the
  drive and the turn do not share the grip. On mud, holding speed takes 74% of the grip (rolling resistance 0.3 against
  traction 0.405), and the body yaws at 0.02 to 0.15 rad/s against 0.2 to 1.0 rad/s commanded at 1 to 2 m/s. On ice a
  turn costs speed. The learned turn response (§7) brings the slalom on flat mud through all gates. The next step: the
  MPC keeps the drive and the turn force difference within the grip of each side, so that it does not ask for a full
  drive and a full turn together.
- **Side bulldozing:** soft ground pushes back on the flank of a side that slides across it, so the scrub grows on
  mud. The plant has only the friction of the patch.

- **Report: ArduRover guided mode against direct drive.** The report argues for direct control of the vehicle by this
  controller. The guided path stays as stock ArduRover: the guided drive does not work around the autopilot, so the
  sweep shows what guided mode costs. The findings for the report, from the guided sweep of the X-Maxx (§14):
  - Load: the autopilot does not know the grade or the rolling resistance of mud, and only the slow I term of its
    speed loop carries the load. On mud the truck lags the plan, then overruns it, or stalls on a 7 to 10% climb (3
    runs `marginal`). Direct drive gives the measured grade and the learned load to the controller.
  - Wheel spin: the autopilot has no traction control, and its I term winds up while the wheels spin. The truck
    overruns the plan, and a speed setpoint cannot brake harder than the autopilot does (12 runs on ice `marginal`).
  - The MAVLink link: the controller measures a 40 Hz IMU in whole mG and no steering angle or drive. On flat dry
    ground the largest lateral error is 0.03 to 0.28 m behind the autopilot, against 0.01 to 0.10 m
    direct.
- **Delay compensation:** the controller does not predict over the age of its measurement and the actuation delay. The
  timestamps and the commands in flight make the prediction possible.
- **Receding-horizon replanner:** the control loop already replans from the pose each cycle where it must: the
  rejoining path (§8) starts at the vehicle, and the speeds ahead are replanned within the learned grip. The value
  left in a separate planner is the split of the speed plan from control, which makes the control step shorter and its
  worst case more certain. Route search already has its own thread (§3d). A lock-free buffer
  hands the plan to the controller, so the control loop does not wait. A triple buffer lets the planner publish and
  the controller read the latest plan with no lock and no copy in the control loop. This goes with the work for the
  deployment target (§18).
- **Obstacle avoidance:** route search (§8) goes around zones and around lethal ground of the map. No perception puts
  obstacles on the map. A waypoint that is itself on an impasse has no way around: the route stays impassable, and the
  operator must move the waypoint.
- **Braking late into a steepening descent:** the controller feels only the grade where it is, and it follows only
  easing trends. As a descent steepens, it brakes a little late. Down a flank beyond the brakes (the skid-steer over
  `steep_hill`), it cannot shed that lateness. It turns across the slope, about 5 m off its path on the two-side
  plant. The fix is to predict
  steepening trends in the controller too, with a limit so that it does not swerve around hills. The fix does not give
  the controller the grade ahead from the map.
- **Judging marginal routes:** `find_impasse` calls some routes traversable that the vehicle cannot drive:
  - a route that needs momentum the vehicle cannot carry, such as a slalom gate at the foot of a climb beyond the
    drive
  - climbs that need about all of the grip margin
  - side slopes steeper than the grip.

  It also misses descents that the brakes cannot hold after an entry at speed. The sweep marks these routes `marginal`
  until the check can judge them.
- **MPPI (an alternative to the QP):** sampling-based MPC that rolls out the slip-capable model. It handles the
  friction limit and non-convex costs directly, with a fixed, deterministic amount of work per cycle. The cost is
  compute. It is attractive only with a spare vector unit or FPGA fabric (§18). On an SoC with no GPU, the QP
  fits better.
- **Move the origin of the map during a long mission.** The map is a plane that touches the earth at the datum. At 20 km
  from it, a distance is about 3 cm short and the plane is 0.18° off the level. At 100 km it is 4 m and 0.9°. REP-105
  moves to another map for this: the vehicle keeps its place on the earth, and the route, the zones, the elevation, the
  estimate and the learned ground change to the new map together.
- **Reverse driving for the operator and the planner.** The control side drives backward (§4), in direct drive and in guided
  mode, but only its caller can ask for it. Open: a reverse gear for the operator, and routes with a change of direction.
- **The speed scaling of ArduRover's steering** (`MOT_SPD_SCA_BASE`), its neutral throttle at rest (`ATC_STOP_SPEED`) and its
  steering at a negative speed in forward travel, in the autopilot plant. All change the guided drives forward, and the scaling needs another tuning of the yaw-rate loop.
- **Additive items:** longitudinal backslide, and a dynamic (tire)
  model. Each fits behind the same `MotionModel` and `VehiclePlant` interfaces, and none of them changes the QP.

## 17. Suggested reconstruction order

1. `vehicle_state`, `motion_model` and `ackermann_model`, with the generic `step` and `linearize`. Unit-test RK4 and
   the exact-c linearization.
2. `condensed_qp`, `qp_solver`, `condensed_horizon` and `tracking_controller`. Then `mpc_controller` for the bare
   bicycle: tracking, input and rate costs, dynamics and input constraints. Make heading hold work.
3. `path`, `speed_profile`, `reference` and `waypoint_mission`. Then `closed_loop_simulation` and an
   `ackermann_plant`. Make waypoint following and the scenarios pass.
4. `skid_steer_model` and `skid_steer_plant`, coupled limits and soft speed bounds. Instantiate the MPC explicitly for
   both.
5. The app and web (variant simulation, knobs, telemetry, server, headless) for visual evidence.
6. In this order:
   - `geodesy` and the waypoint frames
   - `terrain`, `vehicle_body`, `terrain_aware_model`, the grade-aware profile and the local-measurement
     `local_ground`
   - `surface` and `surface_contact`
   - `grip_estimator` and the friction polygon
   - presets and visualization.
7. The real-time pass: the diagnostics split, the cap on the iterations (`QpSettings`), the `QpSolver` that allocates nothing
   in a cycle, and the CPU-time measurement. Then the roadmap (§16).

At each step, write the failing test first. Mutation-check each test that passes at once. Keep `gcc-release` and
`gcc-asan` green.

## 18. Deployment target (embedded SoC + FPGA)

The target is an **embedded SoC control loop beside an FPGA that does the low-level I/O (CANbus)**. It has no GPU, no
ROS and no heavy middleware. For this reason the controller is built from scratch with few dependencies. A framework
such as ROS 2 or Nav2 brings DDS, `rclcpp`, lifecycle and pluginlib, and none of these suits a WCET on a bare loop. The
design already points at this target. The remaining work makes the deployed path static-memory and makes the WCET a
guarantee, not an average.

These parts already fit the target:

- **`control/` and `estimation/` have no I/O and no framework.** `control/` depends on Eigen, merit and
  `costmap/`, which have no dependencies. `estimation/` depends on `control/`. The visualization, the server and httplib are in `app/`,
  which is for the development host. A direct-drive image links `control/` and `estimation/`. It also links `config/`, with
  its JSON library, when it reads its settings from files. A vehicle that plans its own routes also links `planning/`.
- **Concepts for dispatch.** Dispatch is at compile time, with no RTTI and no vtable in the hot loop.
- **A local-measurement controller.** It needs the state estimate, the IMU, the wheel speed, the steering position and the
  drive. The state estimator also needs GNSS and a compass. The controller needs no map. The planner and its map are on
  the application core and send routes down. The guidance needs the ground under its course for the speed profile (§9).
  Map tiles (GIS or similar) and local data from the sensors are expected to supply it. That source is not designed yet.
- **Soft constraints in the MPC** pair with **hard limits in firmware or FPGA** as a deterministic safety backstop
  (defense in depth). The FPGA owns CAN, translates `ControlInput` to frames, and clamps to the hard actuator limits
  whatever the optimizer asks.

These changes are needed for the target, in order:

1. **Static memory for the whole control cycle.** The QP and its solver allocate nothing after the first cycle (§12). The
   reference, the rollout and the output of the controller still do.
2. **A proven solver.** The condensed QP has a fixed size and few operations: a factorization of 60 x 60 and an active-set
   loop with a cap. That is small enough for a checker of each solution, and then for a solver, in SPARK.
3. **Own the execution environment:** a fixed CPU clock (not `powersave`), a pinned core and RT scheduling. This removes
   the measurement jitter of §12. Some silicon pairs application cores, real-time cores and FPGA fabric (for example a
   Zynq UltraScale+-class MPSoC). There the control loop can run on a real-time core for a hard guarantee.
4. **Keep `app/` (visualization, HTTP) out of the deployed image.** It is a target for the development host only.

[Architecture §7b](docs/architecture.md#7b-target) shows the target.

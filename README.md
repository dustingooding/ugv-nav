# ugv-nav: MPC trajectory tracking for Ackermann and skid-steer

ugv-nav is low-level trajectory-tracking control for **Ackermann-steered** (car-like) and **skid-steered** (wheeled
differential-drive) vehicles. It uses linear time-varying model-predictive control (LTV-MPC), solved as a sparse
quadratic program with [OSQP](https://osqp.org). It drives a simulated vehicle to a commanded **heading and speed**,
or along a smooth path through **waypoints** with a curvature-aware speed profile. Waypoints can be in local meters or
in latitude and longitude.

The vehicles drive over terrain (hills, slopes) and variable surface friction (wet, icy, muddy). They lose speed on a
climb, slip on slick ground, and feel the pull of side slopes. The controller predicts only from local measurements:
the grade that it measures and the grip that it learns. A browser dashboard shows the simulation in real time. It has
live tuning knobs, and it changes the vehicle type, terrain and surface at runtime.

The project uses C++23 (GCC 13), CMake and Ninja. CMake fetches the dependencies (Eigen 3.4, OSQP 1.0, nlohmann/json,
cpp-httplib, Catch2, the MAVLink C library). The toolchain comes from the `ugv-nav` Spack environment (see
`spack.yaml`, activated by `.envrc`).

> **[DESIGN.md](DESIGN.md)** is the architecture specification and reconstruction guide. It has the system diagrams,
> the concept-based design, and the physics and MPC formulation. It also has the real-time (WCET) work and the path to
> an embedded SoC + FPGA deployment. It gives enough detail for another engineer to rebuild the project. This README is the
> quickstart for users.

## Build, test, run

```sh
direnv allow                       # or: source .envrc (it also sets CTEST_PARALLEL_LEVEL to the core count)
cmake --preset=gcc-release
cmake --build --preset=gcc-release
ctest --preset=gcc-release           # unit and closed-loop tests, and the operator missions in tests/missions/
ctest --preset=gcc-release-quick   # a sample of the two sweeps below (60 runs), for checks between slices
ctest --preset=gcc-release-sweep   # every vehicle × scenario × terrain × surface against tests/sweep_expectations.txt
ctest --preset=gcc-release-guided  # every X-Maxx combination behind an autopilot (guided_expectations)
ctest --preset=gcc-release-timing  # control rates × actuation delays against tests/timing_expectations.txt (about 20 min)
cmake --build --preset=gcc-release --target timing_table   # the timing results as one table

# Real-time visualizer, then open http://127.0.0.1:8080/
out/build/gcc-release/src/vehicle_sim

# Headless runs: print per-waypoint results and error/solve-time statistics; exit code 0 = objectives met
out/build/gcc-release/src/vehicle_sim --headless --scenario slalom
out/build/gcc-release/src/vehicle_sim --headless --heading 135 --speed 7 --duration 15
out/build/gcc-release/src/vehicle_sim --headless --vehicle warthog --scenario hairpins --csv run.csv
out/build/gcc-release/src/vehicle_sim --headless --vehicle warthog --heading 120 --speed 0   # pivot in place
out/build/gcc-release/src/vehicle_sim --headless --terrain rolling_hills --scenario s_curve
out/build/gcc-release/src/vehicle_sim --headless --terrain ridge --heading 0 --speed 8 --terrain-unaware
out/build/gcc-release/src/vehicle_sim --headless --surface ice --scenario s_curve        # learns the low grip
out/build/gcc-release/src/vehicle_sim --headless --control-rate 100 --sensing-delay 0.01 --actuation-delay 0.02
out/build/gcc-release/src/vehicle_sim --headless --vehicle x_maxx --drive guided --scenario s_curve  # behind an ArduRover autopilot
out/build/gcc-release/src/vehicle_sim --headless --vehicle x_maxx --scenario slalom  # the 1/5-scale RC truck
out/build/gcc-release/src/vehicle_sim --headless --mission tests/missions/two_routes.json  # a scripted operator mission
```

`.envrc` compiles new build directories through the ccache of the Spack environment, and all worktrees of the repo share
the cache. The debug information of a cached object can name the checkout that compiled it
first. To debug with the correct source paths, build with `CCACHE_DISABLE=1`.

GitHub Actions (`.github/workflows/ci.yml`) builds `gcc-release` on each push to `main` and on each pull request. Three
jobs then run the test presets `gcc-release-unit`, `gcc-release-missions` and `gcc-release-quick`. The first two are the
two parts of `gcc-release`. The full, guided and timing sweeps run only locally.

## Operator workflow: gear, routes and approval

- **Gear.** *Drive* follows the route or the heading command. *Park* stops the vehicle along its path at the comfort
  deceleration, then holds it with the service brake, also on a slope. It brakes harder when a zone or lethal ground
  ahead needs it. *Drive* again resumes the route from where the
  vehicle stands. In Drive, before any command and after it arrives at the end of an open route, the vehicle holds
  with the brakes. The visualizer starts in Park; headless runs start in Drive.
- **Replace or append.** A route replaces the course, from the vehicle's position. An appended route adds its points
  after the end of the open route: the vehicle drives on through the join, or starts a new leg after it arrives. A
  closed route takes no append.
- **Approval.** A route waits as the pending route, with a preview. The preview gives the course the vehicle will
  drive, the planner's verdict on the ground the vehicle knows, its length and its time from rest. It also gives the
  route cost on the traversability map (see below). The operator approves or rejects it.
  With auto-approve, a route goes to the vehicle at once. Headless runs use auto-approve.
- **Planning.** In the visualizer, the planner works in its own thread, as on a vehicle: the control loop never waits
  for it, and the vehicle drives, stops or holds while it works. A panel shows that it searches. A newer route takes the
  place of the one that it works on.
- **Required and suggested waypoints.** The path passes through both, and the vehicle drives for both. A suggested
  waypoint (a breadcrumb that shapes the path) is recorded but not scored, and a turn that misses it does not make the
  route impassable. The last waypoint of an open route is always required. In JSON, a point is a pair (required) or
  an object with a kind:

  ```json
  { "frame": "map", "points": [[0, 0], { "point": [30, 6], "kind": "suggested" }, [60, 0]] }
  ```

- **Emergency stop.** *E-STOP* (or `Esc`, from anywhere) brakes as hard as the learned grip and all of the brakes
  allow, along the path, then holds, and latches in Park. Drive is refused while it is latched; routes can still be
  sent and approved. *Release E-STOP* ends it and leaves the vehicle in Park, so it moves only after *Drive*. The
  controller engages it too when its solves fail for `solver_failure_time` (0.5 s, in each vehicle's `guidance`
  settings); the state badge then reads *e-stopped · solver*, and a headless report names the cause.
- **Endpoints.** `POST /api/waypoints` takes `"mode": "replace"` (the default) or `"append"`. It answers before the
  route is planned: the frames give `planning`, then `pending` (or a new course), or `planner_error`. `POST /api/gear
  {"gear": "park" | "drive"}` (409 for Drive during an emergency stop), `POST /api/estop`, `POST /api/estop/release`,
  `GET /api/pending` (the preview), `POST /api/approve`, `POST /api/reject` (gives the route back), and
  `POST /api/auto_approve {"auto_approve": true | false}`. `POST /api/clear` drops the route and the route that waits,
  and the vehicle holds until the next one (409 while it moves). `GET /api/zones` gives the zones, and
  `POST /api/zones {"zones": [{"name", "kind": "keep_out" | "keep_in", "boundary": [[x, y], ...]}]}` replaces them all,
  also while the vehicle drives; with `"frame": "wgs84"` the corners are latitude and longitude. `GET /api/sensor_sets`
  lists the sensor sets, `POST /api/sensor_set {"name": "rtk"}` selects one, and `POST /api/sensors
  {"sensor": "gnss" | "imu" | "compass" | "wheel_speed" | "steering" | "drive", "on": true | false}` switches a sensor
  (400 for one that the vehicle does not have now).
- **Scripted missions** (`--mission FILE`): a list of steps, run in order from a parked start at the first route's
  start. A wait has the rest of `--duration` to end.

  ```json
  { "steps": [
      { "gear": "drive" },
      { "waypoints": [[0, 0], [40, 0]] },
      { "wait": "arrived" },
      { "wait_s": 2 },
      { "auto_approve": false },
      { "waypoints": [[40, 0], [70, 10], [90, 30]], "mode": "replace" },
      { "wait": "pending" },
      { "expect_verdict": "traversable" },
      { "approve": true },
      { "wait": "arrived" },
      { "gear": "park" },
      { "wait": "parked" } ] }
  ```

  A `waypoints` step takes the keys of a `/api/waypoints` body (`frame`, `closed`, `datum`) and `mode`. `wait` is
  `arrived`, `parked`, `pending` or `blocked` (the vehicle is at rest short of lethal ground). `approve: false` rejects the pending route. `expect_verdict` is `traversable` or
  `impassable`. `emergency_stop: true` engages the emergency stop and `false` releases it. `gnss_fault` starts a fault
  of the GNSS receiver with a sensor set that has one (`--sensors`): `{ "jump": [east, north] }` moves the fixes,
  `{ "outage": true }` stops them and `{ "fix": "rtk_float" }` changes their kind, each for an optional `duration_s`
  (see `tests/missions/gnss_*.json`). The report gives each step
  with its time, and the waypoints of every route. The run passes when every
  step did what it states and every required waypoint is within tolerance.

## Configuration files

Every vehicle, terrain, surface and scenario, and the simulation settings, are files in `config/`. Change them, or add
a file, and run again: no rebuild. The files are JSON with `//` and `/* */` comments, in SI units (m, s, rad).

```
config/settings.json      the session (vehicle, terrain, surface, datum, ...) and the simulation (timing, noise, seed)
config/vehicles/NAME.json one vehicle: plant, model, mpc, ground_estimator, speed_profile, guidance, drive (see f150.json)
config/terrains/NAME.json one height field          config/surfaces/NAME.json  one friction field
config/scenarios/NAME.json one course, in the waypoint file format
config/zone_sets/NAME.json one set of keep-in and keep-out zones
config/sensor_sets/NAME.json the sensors of the vehicle and their errors (--sensors NAME; default perfect)
config/overlays/          example overlays (not loaded unless named with --config)
```

The name of a file is the name of its preset: a new file `config/vehicles/heavy_truck.json` gives
`--vehicle heavy_truck` and a new entry in the UI. A vehicle file states the true vehicle (`plant`). The controller's own
copies of plant values (its model geometry, limits, nominal grip, tire stiffness and axle or side layout) follow the
plant unless the file states them, so a plant/model mismatch is one stated value.

Layers apply in this order, each over the one before:

1. `config/` (or `--config-dir DIR`)
2. `--config FILE`, repeatable: an overlay of the same shape that holds only what it changes
3. `--set PATH=VALUE`, repeatable: one value at a dotted path
4. the session flags (`--vehicle`, `--terrain`, `--control-rate`, `--drive`, ...)
5. the UI knobs, at run time

```sh
vehicle_sim --headless --vehicle x_maxx --config config/overlays/x_maxx_heavy_payload.json
vehicle_sim --headless --set vehicles.ackermann.mpc.weights.turn_rate=8 --set simulation.noise.position=0.05
vehicle_sim --vehicle x_maxx --set vehicles.x_maxx.plant.body.mass=13 --dump-config   # every resolved value
curl -s http://127.0.0.1:8080/api/config > tuned.json   # the session with the knob edits, as an overlay
```

A key that names no setting, or a value of the wrong type, is an error that names its full path, for example
`vehicles.x_maxx.plant.body.mas: unknown key`. The `--summary` CSV records the layers of each run in its `config`
column.

**Scenarios:** `s_curve`, `circuit`, `slalom`, `figure_eight`, `hairpins`. All are closed loops on one shared
footprint (core band x 0..100 m, y 0..40 m), and each terrain or surface preset lies over the course. A headless run
ends after one lap and the first two waypoints of the next (`--laps N` for more, `--laps 0` to drive the whole
`--duration`).

**Vehicles:** each modeled on a real vehicle, with its published specifications and marked estimates for the rest:
`f150` (default; a Ford F-150 SuperCrew 4x4 full-size pickup with an autonomy kit), `warthog` (a Clearpath Warthog,
a wheeled skid-steer UGV) and `x_maxx` (a Traxxas X-Maxx 8S, a 1/5-scale RC monster truck with an autonomy payload,
also driven behind an ArduRover autopilot with `--drive guided`).

**Terrains:** `flat` (default), `rolling_hills`, `ridge`, `incline`, `crater`, `steep_hill`, `cliffs`. Each terrain
lies over the shared footprint, so a course runs through the terrain. `steep_hill` is steeper than the drive can climb
on most courses. The impasse check then reports the route as impassable, and the vehicle stops at the foot of the
climb. `cliffs` has a 4 m cliff south of the courses (an escarpment, with ramps at its ends). A route up or down the
cliff is impassable: the climb needs more energy than the vehicle has, and the drop tips it over.

**Traversability map:** the planner builds a costmap of the ground for the active vehicle. It uses the nav2 cost
values: 0 free to 252 very expensive, 254 lethal. The `costmap` section of `settings.json` sets its area, cell size, inflation
and cost weights. Each terrain and surface file has a `confidence` from 0 to 1 (default 0.6): how well the planner
knows that ground. Only ground known with at least `lethal_confidence` (default 0.9) can be lethal. Below it, ground
that the vehicle cannot cross is very expensive, not lethal. A route across lethal ground is impassable there. DESIGN.md ("Confidence from source to cell")
gives the rules from a source to a cell, with a worked example. The route
preview and the headless report give the route cost (mean and highest). To set the confidence for one run:

```sh
vehicle_sim --headless --terrain cliffs --set terrains.cliffs.confidence=1 --set surfaces.dry.confidence=1
```

**Zones:** a file in `config/zone_sets/` declares keep-out and keep-in zones as polygons in the map frame. The vehicle
outline, not only `base_link`, stays outside each keep-out zone and inside the union of the keep-in zones. Keep-in zones
that the vehicle drives between must overlap. The planner keeps `costmap.zone_margin` (default 1 m) from the zone edges,
and route search goes around a zone. A route that starts in a zone may leave it, but not come back. `zone_set` in
`settings.json` names the active set (default none). 
The guidance checks the zones too, at their edges with no margin. On a route and on a heading command, the vehicle stops
`lethal_margin` (default 1 m) short of a zone and holds there (BLOCKED). A heading command never turns to go around a
zone. When a zone is nearer than the planned braking, the vehicle brakes as hard as it can. When the vehicle is in a
keep-out zone or outside the keep-in zones (ZONE BREACH), it makes an urgent stop and holds. The breach is not latched.
It ends when the zones change, or when the vehicle drives out on a route or a heading command that it took while it was in
the zone. A heading command drives it out from a stop, at `guidance.nudge_speed` (default 1 m/s) at most, and only when it
leads out of the zone. The emergency stop is separate. The Warthog turns in place away from a zone in front of it. The
F-150 and the X-Maxx have no reverse, so one that stopped nose-in short of a zone can lack the room to turn away.

**Zone changes while the vehicle drives:** `POST /api/zones`, or a `zones` step of a mission, replaces the zones. The
guidance obeys them at once: the vehicle stops short of a new zone on its course, and the planner searches a way around.
A route that waits for approval gets a new verdict. When a zone comes over the vehicle, or a keep-in zone no longer holds
it, the vehicle makes an urgent stop. The planner then proposes the cheapest way out, forward only, through the approval
gate. That way ends on clear ground: send the next route from there. The zones of the session are in `GET /api/config`,
as the zone set `session`. Waits for `breach` and `clear` follow the zone state in a mission.

```sh
# Around the pond that lies across the route.
vehicle_sim --headless --set zone_set=yard --mission tests/missions/zone_detour.json
```

The guidance also checks its course on a local map that moves with the vehicle (`costmap.local_size`, default a
60 m square). When the vehicle outline would cover lethal ground ahead, the vehicle stops `lethal_margin` (default
1 m) short of that place and holds there on the brakes. It goes on when the ground clears or a new route comes. The
visualizer badge shows STOPPING · LETHAL and then BLOCKED · LETHAL. The headless report gives a `blocked:` line. The
route cost does not set the speed.

**Route search:** a leg of a route that is impassable as drawn is searched around the impasse (a hybrid A* at the
vehicle's turning radius). Search avoids ground that the vehicle cannot pass, whatever its confidence. The planner
judges what is passable on the grip of the map. The grip that the vehicle learned sets its speed. Before a steep climb,
that can hold the vehicle at rest until it learns more grip. Each searched pose keeps a share of the grip, the drive and
the brakes free (`costmap.search.margin`, default 0.4) when a path with that margin exists. The route still passes every
waypoint of the operator. A traversable leg stays as drawn. The preview draws the searched course over the route as
drawn, and the approval panel names the changed legs and the added length. The guidance can find lethal ground on its
course that the planner's map did not know. The planner then puts it on its map and sends the rest of the route,
searched around it, through the approval gate. When the vehicle holds for 5 s before an impasse, the planner also
searches the rest of the route. It sends that route if there is a way around. The way around starts at a place on the
course where the vehicle can stop. The vehicle drives on to that place and waits there for the planner and for the
approval, so the way around fits also when it comes late. `costmap.search` sets the cost penalty and the spacing of the searched waypoints.
`costmap.local_confidence` sets how well the vehicle senses the ground near it.

**Learned ground:** what the vehicle measures of the ground goes onto the planner's map. A slide or the slip of the
tires gives the grip there, grip that the tires delivered without a slide gives a least grip, and the rolling
resistance beyond the vehicle's model gives the drag. Each reading has a standard deviation from the declared
tolerances of its sensors (`acceleration_tolerance`, `grade_tolerance` and the speed and slip tolerances in the vehicle's
`ground_estimator` section, and the position standard deviation of the state estimate, at least
`costmap.learned.position_tolerance`). The confidence on the map comes from it, so the planner trusts a precise reading
more than a rough one. The planner then judges routes and searches on the learned ground. A slide reads
the grip of a sliding tire, which is less than its peak, so the map can be more cautious than the ground. The learned
ground stays for the session, also when the zones change, and goes when the vehicle, terrain or surface changes.
`map_surface` gives the planner a wrong map, to see the vehicle learn the difference:

```sh
# The map holds dry ground where the incline has ice patches. The report gives the least grip learned.
vehicle_sim --headless --vehicle f150 --terrain incline --surface ice_patches --set map_surface=dry \
  --mission tests/missions/learned_ice.json
```

The missions `tests/missions/lethal_cliff*.json` drive an F-150 on a lane beside the cliff:

```sh
# Straight over the cliff, on the shipped confidences: search goes around it by a ramp.
vehicle_sim --headless --vehicle f150 --terrain cliffs --mission tests/missions/over_cliff.json
# The planner knows the cliff: search changes the leg beside the wall before the drive.
vehicle_sim --headless --vehicle f150 --terrain cliffs --set terrains.cliffs.confidence=1 \
  --set surfaces.dry.confidence=1 --mission tests/missions/lethal_cliff.json
# Only the vehicle senses the cliff: it finds the block ahead and replans.
vehicle_sim --headless --vehicle f150 --terrain cliffs --set costmap.local_confidence=1 \
  --mission tests/missions/lethal_cliff.json
```

## Coordinate frames and lat/lon waypoints

The frames follow the ROS conventions: REP-103 for axes, REP-105 for frame names.

| Frame | Meaning | Used for |
|---|---|---|
| `wgs84` (`earth`) | latitude/longitude on the WGS-84 ellipsoid (ECEF internally) | waypoint input, telemetry |
| `map` | east-north-up plane tangent to the ellipsoid at a datum: x = east, y = north [m], yaw counter-clockwise from east | planning, control, simulation, drawing |
| `base_link` | the vehicle reference point (rear axle for the Ackermann, center for the skid-steer) | vehicle state |

Planning, control and simulation all run in `map`. `control::MapFrame` (`control/geodesy.hpp`) is the only
translation between `wgs84` and `map`. It converts exactly through ECEF. Within a few kilometers of the datum, the
tangent plane matches the ground to millimeters. The project has only these frames. The simulation has no odometry
drift, so an `odom` frame is the identity and is not modeled.

Waypoints can be in either frame. The `POST /api/waypoints` body and `--waypoints FILE` use the same format (see
`examples/`):

```json
{ "frame": "map",   "closed": true,  "points": [[0, 0], [40, 0], [55, 20]] }
{ "frame": "wgs84", "closed": false, "points": [[40.0, -105.0], [40.0, -104.9997]], "datum": [40.0, -105.0] }
```

These rules set the datum:

- The default datum is Upper Beaver Meadows in Rocky Mountain National Park. `--datum LAT,LON` overrides it. `POST
  /api/datum {"datum": [lat, lon]}` moves it, and the course stays at the same place in `map`.
- `wgs84` waypoints use the `datum` of the request if it has one. Otherwise they use the current datum.
- If a point is more than 20 km from the datum, the datum moves to the first point. The vehicle then restarts at the
  start of the course.
- A teleport moves it with the vehicle. In the UI, paste `latitude, longitude` in decimal degrees into the toolbar and
  press *Teleport*. The vehicle is then at rest at that place, in Park and heading east, on the real elevation of the
  ground there. The route, the zones and the learned ground stay behind. An emergency stop stays engaged. When the
  elevation does not load, the UI says so and the ground is that of the terrain preset. The endpoint is
  `POST /api/teleport {"position": [lat, lon], "elevation": {grid}}`, with the grid of `/api/elevation` or none. On
  ground steeper than about 70% the brakes do not hold the F-150, so it slides.

With real elevation on the map (*Load elevation* or *Teleport*), the UI loads more of it before it sends a route that
leaves the loaded area, and when the vehicle comes near the edge. An area is at most 10 km long. Past it the ground is
flat.

In the UI, *Enter coordinates* opens a panel for points in either frame. The panel starts with the active course,
converted to the selected frame. The readout shows the latitude and longitude of the vehicle.

```sh
out/build/gcc-release/src/vehicle_sim --headless --waypoints examples/wgs84_s_curve.json
```

## Terrain

Terrain is a smooth height field `h(x, y)` over the `map` frame: a constant grade plus Gaussian hills and hollows
(`control::Terrain`). It has analytic gradients, so the plant and the MPC linearization can both use it. The
Ackermann vehicle is a rigid body on two axles, and the skid-steer is a point mass. Both ride the surface in 3D.

| Effect | Plant (true vehicle) | MPC prediction (`TerrainAwareModel<Kinematics>`) |
|---|---|---|
| Grade | gravity along the surface, `g sin θ` downhill | the *current* local gradient (IMU), with its easing trend |
| Rolling resistance, drag | `C_rr` × normal load, `½ρ C_dA v²/m` | the same body parameters, plus a learned unmodeled load |
| Horizontal motion | surface speed × cos θ | the same |
| Traction | brush-model tire force within μN | a friction polygon within the learned grip |
| Power | drive ≤ P / (m v) | the speed planner |
| At rest on a slope | the brakes hold the vehicle if they can grip | a soft `v ≥ 0` keeps the QP feasible |

**The controller holds no terrain map.** The global planner uses the map. The local MPC uses only local measurements.
Each control cycle, the control runtime sets the terrain of the prediction model to a *constant-gradient plane*. The
plane is the ground slope of the state estimate (`StateEstimate::slope`), which comes from the attitude. It also
passes the slope trend of the estimate (the pitch rate over the speed), and the model follows that trend only toward
level. This is adaptive
MPC: it predicts the consequences of the present conditions. On a constant incline the prediction is exact. Over a
crest, the trend lets the controller see the climb ease off. As a descent steepens, the controller brakes a little
late, because only a map can show how far the steepening continues.

The controller uses the grade in these ways:

- **The acceleration input is the drive acceleration.** The model subtracts the road load, and the feedforward adds it
  back (`MotionModel::feedforward_acceleration`). The controller thus plans a climb in advance.
- **Grade-aware speed planning.** The forward and backward passes of the speed profile use the net acceleration that
  is available: `min(comfort cap, min(drive limits) − road load)`, and the same for braking. The plan holds speeds
  that the drive can reach uphill and that the brakes can shed downhill. Before an impassable slope, the plan goes to
  zero.
- **Reachable speed reference.** In waypoint mode the reference speed starts at the measured speed. It ramps toward the
  profile at the available acceleration.
- **Rate cost relative to imposed changes.** The jerk and turn-rate weights apply only to input changes beyond the
  imposed changes. The environment imposes road-load changes over a crest and curvature changes along the path. Grade compensation
  thus has no smoothing cost. Changes of the speed plan and feedback corrections keep the cost.
- **Soft speed bounds.** `0 ≤ v ≤ v_max` has a slack with a penalty. The QP stays feasible when the prediction shows
  that the vehicle cannot hold the slope.

The *Terrain-aware prediction* knob (or `--terrain-unaware`) makes the controller and the planner use flat ground.
The plant still drives the terrain. On a constant incline the local-grade controller holds speed with a steady-state
error near zero. A flat-ground controller has a constant speed deficit there (`tests/test_closed_loop.cpp`).

## Surface friction and sliding

Friction is a property of the surface: a field of grip and rolling-resistance multipliers over the `map` frame
(`control::SurfaceField`). It is independent of the height field. Flat ground can be slick, and a hill can have good
grip. **Grip limits the vehicle only when something demands force:** drive, braking or cornering. A vehicle that coasts
straight on flat ice keeps its speed. The ice affects it when it brakes or turns.

The skid-steer plant models the contact as a ground force on a point mass (`control::step_contact`). The Ackermann
plant is a rigid body on two axles (`control::step_wheeled_body`): each axle has its own load, the grip of the ground
under it and its own wheel speed. The drivetrain splits the drive between the axles, and the yaw rate comes from the
moments of the axle forces. Both use the same tire behavior:

- **Brush-model slip curve.** A tire passes force only when it slips. A light force needs a slip proportional to the
  force. Near the grip limit μN the curve bends over, and past its peak the force decreases toward a sliding fraction
  of the grip. Sides keep their grip to a higher slip and lose less of it when they slide.
- **Combined slip.** The force along the heading (drive or braking) and the force across it (cornering, the pull of a
  side slope) share the grip. When the demand exceeds the grip, the vehicle slides. It understeers wide on a slick
  corner, or drifts downhill across a side slope.
- **Wheel spin and lockup.** Torque-driven wheels spin or lock when the drive is more than the slide can pass. The
  plants have no traction control and no ABS.
- **Understeer and oversteer (Ackermann).** A front axle that cannot carry its cornering force slides, and the vehicle
  turns less than its steering asks. A rear axle that locks, spins or passes its grip slides out, and the vehicle turns
  more. The vehicle geometry (center of mass, inertia, IMU mount, axle contacts) is a set of poses in `base_link`.

The vehicle learns the surface from local sensors (`control::GroundEstimator`):

- On ground that it did not feel yet, it starts with a low grip estimate and raises it while the ground holds.
- The wheel slip shows the grip before a slide occurs, because the slip grows faster than the drive near the limit.
- A confirmed slide drops the estimate at once to the grip that the IMU shows.

A **friction polygon** in the QP keeps the drive and the lateral force within a margin of the learned grip. Each cycle,
guidance replans the speeds ahead within the learned grip, so the vehicle slows before corners on slick ground. A
disturbance estimator learns an unmodeled longitudinal load, such as the drag of mud, from the speed error.

**Surface presets:** `dry`, `wet`, `ice`, `mud`, `ice_patches`, `mud_patches` (`--surface NAME`, or the UI selector).
The world view tints slick ground blue and sticky ground orange. The readout shows the surface grip and the lateral slip below the vehicle.

## Visualizer

- **Operator controls** (top bar). Buttons are actions and say what they do; badges are states and say what is so.
  - *E-STOP* (red, `Esc`) and *Release E-STOP* (shown only while the stop is latched).
  - *Park* (`P`) and *Drive* (`G`). *Drive* is disabled while the emergency stop is latched.
  - The *vehicle* state badge: *e-stopped*, *stopping*, *parked*, *driving*, *holding* or *arrived*, with the route
    number.
- **Vehicle selector** (top bar): changes the vehicle type in place. The current pose and guidance stay (heading
  command or waypoint course), and each type keeps its own tuning.
- **World view**:
  - The vehicle: for the Ackermann, a body with steered front wheels. For the skid-steer, a body, two sides, and an
    arrow for each side proportional to its speed.
  - The trail of the vehicle, and the course shaded by planned speed.
  - A tolerance ring for each waypoint, marked ✓ or ✗ after the vehicle passes it. A suggested waypoint is a small
    hollow mark with no ring.
  - The pending route, dashed and shaded by planned speed, with a red cross at an impasse.
  - The MPC reference (orange dots, one for each horizon step) and the predicted trajectory of the MPC (aqua), on top.
  - In heading mode, an arrow for the commanded direction.
  - The planner's costmap (`C` or the *costmap* checkbox shows or hides it): one square for each cell. Graded cost
    goes from clear (free) through yellow to red. Inscribed cells are dark red, lethal cells magenta, and unknown
    cells grey. The layer shows the sensed ground that a block adds to the map and the ground that the vehicle learns.
    The planner's map starts with a fixed area (`costmap.min_x` to `max_y`) and grows to cover each route and the
    vehicle (`costmap.growth`). For a route in a box of more than 1 km², it covers a strip of 60 m on each side of the
    route, and the planner finds ways around on that strip only. A large map shows several cells as one square.
  - The guidance's local map (`L` or the *local map* checkbox): the square around the vehicle (`costmap.local_size`)
    where the guidance checks its course for lethal ground, in the same colors, with a dashed magenta edge. It moves
    with the vehicle, and the view asks for it at most twice a second.
  - The zones: a keep-out zone is filled red, and a keep-in zone has a green edge.
- **Zones** (the *Zones* button): a panel with the list of the zones. *Draw keep-out zone* and *Draw keep-in zone* start a
  new one: click the map for each corner. *Edit* opens a zone again. A click on an edge adds a corner there, a drag moves a
  corner, and a right-click removes the corner under the mouse, or the last one. Nothing changes for the vehicle until
  *Save*; then it obeys the zones at once, also while it drives. *Delete* asks first. *ZONE BREACH* in the state badge
  means that the vehicle is in a keep-out zone or outside the keep-in zones; the tooltip says which. The zones last for the
  session. To keep them, save `GET /api/config`.
- **Driver HUD** (bottom left of the world view; `H` or the *HUD* checkbox shows or hides it):
  - A steering wheel that turns with the steering, full lock at 135°. The arc fills toward the turn and turns amber
    at full lock. A white ring marks the commanded steering. For the skid-steer, the wheel shows the yaw rate.
  - Brake and gas bars: the drive as a fraction of the brake and drive limits, with a dashed mark for the command.
  - A speedometer with the target speed as an orange tick. The scale grows to fit and does not shrink.
  - Lamps: *SLIP* when the tires slide sideways more than 0.3 m/s, *GRIP* on slick ground, *ARRIVED* at the end of
    an open route, *E-STOPPED* while the emergency stop is latched, and the grade. The gear shows under the wheel.
- **Charts** (rolling 20 s, with a shared crosshair when you hover over a chart):
  - speed and target
  - turn input and command, with ±limit: steering angle for the Ackermann, yaw rate for the skid-steer
  - acceleration and command, with limits
  - cross-track error
  - heading error
  - QP solve time.
- **Waypoint objectives** table: each passed waypoint by route and index, its closest approach, and whether it was
  within tolerance. Suggested waypoints show grey as *near* or *wide*, not scored.
- **Approval panel** (top right, while a route waits): replace or append, the verdict, the number of waypoints, the
  length and the time from rest. *Approve* (key `A`) sends it to the vehicle, *Edit* drops it and opens its points for
  editing, *Reject* drops it.
- **Controls**:
  - *Waypoints* tab: select a preset, or use *Draw waypoints*. Click to add a point, shift-click a point to change it
    between required and suggested, right-click to undo, choose *replace* or *append*, and click *Send*. The
    *auto-approve* checkbox sends each route to the vehicle with no approval. In *Enter coordinates*, add `suggested`
    after a point to make it a breadcrumb. *Clear waypoints* drops the route, the route that waits and the trail, and
    opens an empty draft on the clean view. It is available when the vehicle is at rest; Park stops it.
  - *Heading & speed* tab: sliders or arrow keys.
  - Buttons: *Pause*/*Step*, *Reset*, and *Disturb* (moves the vehicle 1.5 m sideways and 14° off heading).
  - Mouse: scroll to zoom, drag to pan. A pan turns off follow mode, and `F` turns it on again.
- **Sensors**: select the sensor set, and switch each sensor off and on while the vehicle drives. A sensor that is off
  gives no readings, as with its cable pulled, and the vehicle drives on with the others. The panel starts with
  `perfect`, where the simulator gives the true position and heading, so GNSS and compass are grey: select `rtk` to
  switch them. A change of the set starts the estimator again, which stops a moving vehicle for a moment. *Estimate*
  shows what the position comes from, its standard deviations and its age. With GNSS off it reads *wheels carry speed*,
  with the wheel speed off too *dead reckoning*, and with the IMU off *stale*: the vehicle then drives on with the last
  estimate, so stop it with *E-STOP* or *Park*. In guided mode the autopilot has its own sensors, and all are grey.
- **Tuning knobs**: you can change each parameter below while the simulation runs. The panel shows the knobs for the
  active vehicle type. A • marks each changed knob, and *Restore defaults* resets them all.

## Architecture

```
src/control/              library control::control (namespace control): guidance and control, no I/O, no plant
  vehicle_state           shared 4-state / 2-input types and limit structs
  angles                  angle wrapping and unwrapping
  motion_model            MotionModel concept; generic RK4 step + discrete linearization (A, B, c)
  ackermann_model         kinematic bicycle (turn input = steering angle δ)
  skid_steer_model        unicycle (turn input = yaw rate ω) with coupled side-speed limits |v ± ωB/2| ≤ v_side
  geodesy                 MapFrame: wgs84 (lat/lon) <-> map (ENU meters) via ECEF; the only frame translation
  terrain                 height field: constant grade + Gaussian hills, analytic gradient, slope, in-plane gravity
  surface                 grip and rolling-resistance field; with_surface() gives the local body
  vehicle_body            point-mass longitudinal physics: road load (grade, rolling, drag), traction/power limits
  chassis                 vehicle geometry as poses in base_link; axle loads with load transfer; yaw inertia
  drivetrain              driven axles and center differential (open, limited-slip, locked): splits the drive
  terrain_aware_model     TerrainAwareModel<Kinematics>: wraps a kinematic model with terrain + body; a MotionModel
  disturbed_model         a MotionModel with a learned constant longitudinal load
  grip_estimator          learns the grip from slides and wheel slip, with caution on new ground
  disturbance_estimator   learns the unmodeled longitudinal load from the speed error
  ground_estimator        GroundEstimator<MotionModel>: the grip, the load and the turn response in one GroundEstimate
  path                    centripetal Catmull-Rom spline through waypoints, arc-length sampled; projection
  dubins                  shortest forward path between two poses at a turning radius
  speed_profile           v(s) from cruise speed, lateral accel, grade, grip, drive swing; impasse check
  reference               heading/speed references; Course::reference_from(s) and the rejoining reference
  qp_solver               persistent RAII wrapper over OSQP (Eigen sparse in, status/solution/timing out)
  mpc_controller          MpcController<MotionModel>: QP assembly, SQP iterations, warm start, safe fallback
  waypoint_mission        progress along the course, laps, closest approach to each waypoint
  tracking_controller     ControlRequest/ControllerOutput and the TrackingController concept
  state_estimate          StateEstimate: the state with its covariance, status and age, and the ground slope
  local_ground            the estimated slope and its trend for the prediction models, and no map
  control_runtime         ControlRuntime: one cycle of guidance, ground estimator, controller and drive
src/mavlink/              library mavlink_link::link (namespace mavlink_link): the MAVLink messages of guided mode
  codec                   encoder, parser and decoders: guided setpoint, HEARTBEAT, ATTITUDE, SCALED_IMU,
                          LOCAL_POSITION_NED, WHEEL_DISTANCE, SERVO_OUTPUT_RAW; NED/FRD to ENU/FLU
  telemetry_receiver      the companion side: the latest of each message as the controller's measurement
src/estimation/           library estimation::estimation (namespace estimation): parts of the state estimator
  clock_mapping           local time of the stamps of a sensor's own clock, from the least delay of its samples
  vehicle_readings        readings of a compass, of a vehicle that stands still and of wheels with no side slip
  navigation_filter       error-state Kalman filter: IMU prediction, GNSS and vehicle readings, covariance
  start_at_rest           start of the filter from the mean acceleration, a fix and a compass reading
  replaying_filter        uses late readings at their own time: snapshots of the filter and a bounded replay
  state_estimator         the estimate and the IMU reading from the readings as they arrive: clocks, standstill, start,
                          filter
  ring_buffer             queue of fixed size, with no allocation after construction
src/simulation/           library sim::simulation (namespace sim): the simulated vehicles and the closed-loop harness
  tire                    brush-model tire force: slip curve, sliding force, wheel spin and lockup
  surface_contact         3D point-mass contact (skid-steer): ground force on the surface
  wheeled_body            3D rigid body on wheel contacts: grip as a lateral constraint, slides, yaw dynamics
  vehicle_plant           VehiclePlant concept for the "true" simulated vehicles
  ackermann_plant         steering and drive lags, limits, power, brake balance, two-axle rigid body, brake hold
  skid_steer_plant        side mixer: per-side lag, saturation, turn efficiency, surface contact
  autopilot_plant         Ackermann plant behind an ArduRover autopilot in guided mode: speed and yaw-rate loops
  autopilot_telemetry     the autopilot side: streams the telemetry messages at their rates
  mavlink_guided_link     the MAVLink link between the controller and the autopilot, with its CPU time
  closed_loop_simulation  ClosedLoopSimulation<VehiclePlant, TrackingController, Drive, Link>: ZOH control, plant at
                          physics rate; a direct link or MAVLink
  ground_truth_slope      the truth provider's slope and slope trend under the vehicle, for the state estimate
src/config/                vehicle_config (namespace config): strict JSON documents for the control-side parameters
src/app/                  app::support and the vehicle_sim executable (namespace app): settings loaded from config/,
                          knobs, scenarios, terrain + surface presets, waypoint input (map/wgs84), telemetry JSON,
                          HTTP/SSE server (std::variant over both simulation types), headless runner
config/                   the configuration files (see Configuration files)
examples/                 waypoint files in the map and wgs84 frames
web/                      dashboard (plain HTML/CSS/JS, no build step), served by the executable
tests/                    Catch2 unit tests and closed-loop acceptance tests for both vehicles
```

Each library keeps its headers in `include/<namespace>/`, apart from its sources: for example
`src/simulation/include/sim/ackermann_plant.hpp`, included as `"sim/ackermann_plant.hpp"`. Guidance and control run on
the vehicle, so the control library does not see the simulation headers. The `guidance_tests` executable links only
the control library, and a test checks that the control library defines no simulation symbol.

Concepts compose all the parts:

- `MotionModel` is the prediction model of the controller. It supplies the derivative and Jacobians, the turn limits,
  the coupled linear limits, the curvature feedforward and the fallback turn command.
- `MpcController<Model>` has one definition. The library instantiates it explicitly for `AckermannModel` and
  `SkidSteerModel` and their wrappers. To add a vehicle type, write a new model and plant. The QP code stays the same.
- `ClosedLoopSimulation` takes any `VehiclePlant`, `TrackingController` and ground estimator.
  `tests/test_simulation_timing.cpp` injects a counting test double to verify the schedule of the control rate.

## MPC formulation

The state is `z = [x, y, ψ, v]` (reference-point position, heading, speed). The input is `u = [a, turn]`. Both vehicles
share `ẋ = v cos ψ`, `ẏ = v sin ψ` and `v̇ = a`. They differ in the turn input:

| | Ackermann | Skid-steer |
|---|---|---|
| Reference point | rear axle | geometric center |
| Turn input | steering angle δ | yaw rate ω |
| Yaw dynamics | `ψ̇ = v tan δ / L` | `ψ̇ = ω` |
| Turn limits | `|δ| ≤ δ_max`, `|Δδ| ≤ δ̇_max·dt` | `|ω| ≤ ω_max`, `|Δω| ≤ ω̇_max·dt` |
| Coupled limits | none | each side: `|v ± ω B/2| ≤ v_side` (soft) |
| Curvature feedforward | `δ_ff = atan(L κ)` | `ω_ff = v κ` |
| Can turn at v = 0 | no | yes (pivot) |
| Solver-failure fallback | hold steering, brake gently | ω = 0, brake gently |

The skid-steer plant receives `[a, ω]` and mixes it into side speed targets, `v_l,r = v_sp ∓ ω B/2`. Each side then
lags, has a rate limit and saturates independently. A turn efficiency below 1 models side slip. The MPC sees only the
vehicle speed and yaw rate. The coupled limit lets it trade forward speed for yaw rate, so it plans only turns that the
sides can make.

At each control period:

1. **Reference.**
   - Heading mode: a constant heading and speed over the horizon. The controller does not track position.
   - Waypoint mode: the controller projects the measured position onto the path. It makes N+1 points that advance
     along the arc at the profiled speed, `s_{k+1} = s_k + v(s_k)·dt`. This spatial re-anchoring keeps the reference
     near a slow vehicle.
   - Off the path and facing away from it, the reference follows a Dubins path back to the course.
   - The reference yaw is unwrapped to be continuous with the vehicle heading.
   - The feedforward inputs are the curvature feedforward of the model (above) and `a_ff` = road load + `Δv_ref / dt`.
2. **Nominal trajectory.** The previous optimal inputs, shifted by the elapsed time, are rolled out from the measured
   state with the nonlinear RK4 model. The first solve uses the feedforward inputs.
3. **Linearize** along that trajectory: `z_{k+1} = A_k z_k + B_k u_k + c_k`. The affine term `c_k` makes the linear
   model match RK4 exactly at the nominal point.
4. **Solve the QP** over `[z_0..z_N, u_0..u_{N-1}]`:

   ```
   min  Σ_{k=1..N} ½ (z_k − r_k)ᵀ Q_k (z_k − r_k)       (Q_N scaled by the terminal factor)
      + Σ_{k=0..N-1} ½ (u_k − u_ff,k)ᵀ R (u_k − u_ff,k)
      + Σ_{k=0..N-1} ½ ((u_k − u_{k−1}) / dt)ᵀ R_Δ ((u_k − u_{k−1}) / dt)     (u_{−1} = last applied command)
   s.t. z_0 = measured state
        z_{k+1} = A_k z_k + B_k u_k + c_k
        −a_brake ≤ a_k ≤ a_max,  |turn_k| ≤ turn_max
        |turn_k − turn_{k−1}| ≤ turn_rate_max · dt
        0 ≤ v_k ≤ v_max                                          (soft)
        lower ≤ α v_k + β turn_k ± s_k ≤ upper,  s_k ≥ 0       (coupled limits, if the model has any)
        drive and lateral force within the friction polygon      (soft)
   ```

   Slacks `s_k` cost `w_viol·(s + s²)`. The L1 term makes a limit exact when the QP can meet it. The slack keeps the
   QP feasible when the measured state already violates the limit.

   The position block of `Q_k` is `w_lon·t tᵀ + w_lat·n nᵀ`, where `t` and `n` are the tangent and normal of the
   reference. Cross-track and along-track errors thus have separate weights.
5. **SQP iterations > 1** linearize again around the new solution and solve again. This helps with large heading
   changes.
6. Apply `u_0` (zero-order hold) and warm-start the next solve. If OSQP gives no usable solution, the controller
   applies the fallback turn command of the model, brakes gently, and drops the warm start.

The cost penalizes jerk, and no constraint limits it. A hard jerk limit together with `v ≥ 0` can be infeasible near a
stop. In this form, the QP is feasible from any measured state.

## Tuning knobs

Both vehicles have these knobs. Each vehicle type keeps its own values.

| Group | Knob | Effect |
|---|---|---|
| MPC horizon | Horizon steps N, prediction step | Look-ahead = N·dt (default 3 s). A longer look-ahead is smoother and sees corners sooner, with more compute |
| | Control period | How often the controller solves the QP (default 20 Hz) |
| | SQP iterations | Linearizations per solve. More iterations help on aggressive maneuvers |
| Cost weights (log sliders) | Lateral / longitudinal / heading / speed | Tracking stiffness for each error |
| | Acceleration / turn effort | Penalty on deviation from the feedforward. A higher value is gentler, with more lag |
| | Jerk / turn rate | Smoothness. The turn-rate weight is the main damping knob for weaving |
| | Terminal factor | Extra weight on the end of the horizon. It improves stability for short horizons |
| Actuator limits | Accel, decel, top speed | Hard limits for both the plant and the QP |
| True vehicle | Sensor noise σ (position, heading, speed, IMU acceleration, gyro, wheel speed) | Measurement noise that the controller sees |
| Guidance | Cruise speed, max lateral accel, profile accel/decel, waypoint tolerance | The shape of the speed profile, and the distance that counts as "achieved" |
| | Soft-limit violation | Slack penalty on soft limits: speed range, and the skid-steer side speeds |
| True vehicle | Mass, rolling resistance, drag area, traction μ, max drive power | Body physics. The controller uses the same values |
| Terrain | Height scale, surface grip scale, *Terrain-aware prediction* | Scale the selected terrain and the surface grip. Turn off the grade knowledge of the controller |
| QP solver | Max ADMM iterations, tolerance | Accuracy against solve time |
| Simulation | Time scale | 0.1× to 5× real time |

Knobs for one vehicle type:

| Vehicle | Knob | Effect |
|---|---|---|
| Ackermann | Model wheelbase | The wheelbase that the controller uses. Set it different from the true wheelbase to study model mismatch |
| | Max steering angle / rate | Hard limits for both the plant and the QP |
| | True wheelbase, steering lag τ, drive/brake lag τ | Plant dynamics that the controller does not model |
| Skid-steer | Model track width | The track width that the controller uses in the side-speed limits |
| | Max side speed, max yaw rate | Hard limits for both the plant and the QP |
| | Max yaw acceleration | The turn-rate limit of the MPC |
| | True track width, side drive lag τ, side acceleration limit | Plant dynamics that the controller does not model |
| | Turn efficiency | The fraction of the commanded yaw rate that the sides achieve (slip). A value below 1 is a model mismatch that the MPC must reject |

Things to try:

- Raise *Steering lag τ* to 0.5 s. The vehicle starts to weave. To recover, raise the *steering rate* weight or make the
  horizon longer.
- Set *Model wheelbase* 30% off the true value. The vehicle still tracks, with a small curvature bias.
- Decrease *lateral* to 0.1. The vehicle cuts corners.
- Decrease *Horizon steps* to 5. The vehicle overshoots on hairpins.
- Terrain `ridge`, heading mode east at 8 m/s: toggle *Terrain-aware prediction* and watch the speed chart.
- Terrain `steep_hill`: the planner stops the vehicle at the foot of the climb, and the QP stays feasible.
- Skid-steer: decrease *Turn efficiency* to 0.6. Turns lag at first, then feedback closes the gap.
- Skid-steer: in heading mode, set the speed to 0 and select a new heading. The vehicle pivots in place.
- Skid-steer: decrease *Max side speed* toward the cruise speed. The MPC slows in corners to give the sides the speed
  difference that a turn needs.
- Surface `ice`, Ackermann on the `slalom`: the vehicle starts gently, learns the low grip from the wheel slip, and
  plans its corners within that grip.
- Surface `ice_patches` over a scenario: watch the grip and lateral slip readout as the vehicle crosses a blue patch.
- Surface `mud`: the skid-steer meets high rolling resistance. The disturbance estimator learns the load.
- A side slope (`incline`) with a low *Surface grip scale*: the pull of the slope uses part of the grip, so the planner
  corners more slowly.

## Results (default tuning, headless)

The table gives the maximum and RMS cross-track error over a 120 s run of at least one full lap, on dry ground. Each
run met every waypoint within tolerance.

| Vehicle | Scenario | flat | rolling_hills | ridge | crater |
|---|---|---|---|---|---|
| Ackermann | s_curve | 0.18 / 0.06 m | 0.25 / 0.10 m | 0.30 / 0.10 m | 0.18 / 0.06 m |
| Ackermann | circuit | 0.09 / 0.04 m | 0.38 / 0.08 m | 0.15 / 0.05 m | 0.12 / 0.06 m |
| Ackermann | hairpins | 0.65 / 0.19 m | 0.72 / 0.22 m | 0.62 / 0.19 m | 0.63 / 0.21 m |
| Skid-steer | s_curve | 0.12 / 0.04 m | 0.16 / 0.06 m | 0.19 / 0.06 m | 0.16 / 0.05 m |
| Skid-steer | circuit | 0.06 / 0.02 m | 0.16 / 0.04 m | 0.10 / 0.03 m | 0.09 / 0.02 m |
| Skid-steer | hairpins | 0.19 / 0.04 m | 0.21 / 0.07 m | 0.21 / 0.05 m | 0.22 / 0.07 m |

- The mean QP solve time is 0.7–1.3 ms, and the maximum is about 5 ms, with no failures. The development host runs the
  `powersave` CPU governor, which slows these times by about 2× (see DESIGN.md §12).
- The skid-steer cruises at 3.5 m/s, and the Ackermann at 8 m/s. This explains most of the difference in error.
- A skid-steer pivot to 120° at 0 m/s has no translation. It overshoots by about 17° and settles in about 5 s.

## Modeling limitations

- **Point contact.** The ground force acts at one point on the mass. The model has no per-wheel or per-side
  load, no load transfer, no suspension and no roll. A vehicle cannot tip over. The Ackermann drive uses the grip of
  all wheels together, as an ideal 4x4. The skid-steer has no scrub moment.
- **Quasi-static tires.** The slip curve applies at once. The model has no relaxation length or other transient tire
  dynamics.
- **No longitudinal backslide.** When the brakes can grip a slope, they hold the vehicle. When a slope is too steep to
  climb, the vehicle stops and holds. It does not slide back down the fall line.
- **Late braking into a steepening descent.** The controller follows the grade trend only toward level. As a descent
  steepens, it brakes a little late. Down a flank beyond the brakes, the vehicle can turn across the slope and leave
  its path.
- **Power limit only in the planner.** The speed planner respects the power limit. The MPC bounds only the drive input
  and the friction polygon.
- **A kinematic prediction model.** It suits lateral accelerations below about 0.4 g. For aggressive driving, use a
  dynamic bicycle model behind the same interface.
- **Forward driving only.** The QP enforces `v ≥ 0`, and the plant does not reverse.
- **Actuator lag is not in the prediction model.** It shows as model mismatch. A state that includes the turn input
  can capture it.
- **Skid-steer pivots overshoot.** A large pivot at zero speed overshoots by about 17° before it settles, because the
  model has no side lag. A higher turn-rate weight gives less overshoot and a slower turn.
- **No computation delay.** A solve takes about 1 ms, so the command applies in the same control period.

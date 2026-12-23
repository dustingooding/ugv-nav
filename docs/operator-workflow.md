# Operator workflow: gear, routes and approval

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
  route cost on the [traversability map](traversability.md). The operator approves or rejects it.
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

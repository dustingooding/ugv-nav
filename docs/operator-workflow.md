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
  With auto-approve, a route goes to the vehicle at once. Headless runs use auto-approve. A preset course in the
  visualizer replaces the course at once with no approval.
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
  allow, along the path, then holds, and latches in Park. While it is latched, Drive is refused, but the
  operator can still send and approve routes. *Release E-STOP* ends it and leaves the vehicle in Park, so it moves only after *Drive*. The
  controller engages it too when its solves fail for `solver_failure_time` (default 0.5 s, a value of the `guidance`
  section of a vehicle file). The state badge then reads *e-stopped · solver*, and a headless report names the cause.
- **Endpoints.** The dashboard does all of this over HTTP. See [HTTP endpoints](http-api.md).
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

  Each step is an object with one of these keys:

  | Step | Value |
  |---|---|
  | `gear` | `"park"` or `"drive"` |
  | `waypoints` | Points, with the other keys of a `/api/waypoints` body (`frame`, `closed`, `datum`, `most_offset`) and `mode` (`"replace"` or `"append"`) |
  | `zones` | The zones of the session, as `/api/zones` takes them, with an optional `frame` |
  | `wait` | An event of the table below |
  | `wait_s` | A time in seconds |
  | `auto_approve` | `true` or `false` |
  | `approve` | `true` approves the pending route, `false` rejects it |
  | `expect_verdict` | `"traversable"` or `"impassable"`: the verdict on the last route |
  | `emergency_stop` | `true` engages the emergency stop, `false` releases it |
  | `sensors` | Names of sensors, as `/api/sensors` takes them, each with `true` or `false`. `{"navigation_filter": false}` stops the vehicle's own filter |
  | `gnss_fault` | A fault of the GNSS receiver: exactly one of `jump`, `outage` and `fix`, and an optional `duration_s`. In guided drive, only `outage` |

  | Event of `wait` | The wait ends when |
  |---|---|
  | `arrived` | the vehicle is at the end of its route |
  | `parked` | the vehicle is at rest in Park |
  | `pending` | a route waits for approval |
  | `blocked` | the vehicle is at rest short of lethal ground or a zone, or where it waits for a new route |
  | `breach` | the vehicle is in a zone breach |
  | `clear` | the vehicle is in no zone breach |

  A GNSS fault needs a sensor set with a receiver (`--sensors`). `{ "jump": [east, north] }` moves the fixes [m],
  `{ "outage": true }` stops them, and `{ "fix": "code_only" }` changes their kind (`code_only`, `rtk_float` or
  `rtk_fixed`). See `tests/missions/gnss_*.json`.

  The report gives each step with its time, and the waypoints of every route. The run passes when every step did what it
  states and every required waypoint is within tolerance.

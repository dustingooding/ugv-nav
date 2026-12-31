# HTTP endpoints

`vehicle_sim` serves the dashboard and these endpoints on `127.0.0.1:8080` (`--host`, `--port`). The bodies and the
answers are JSON. A request that is not valid gives 400, and one that the vehicle refuses in its present state gives 409.
Both have `{"error": "..."}`. [Operator workflow](operator-workflow.md) explains the gear, the routes and the approval.

## Drive the vehicle

| Endpoint | Body | Effect |
|---|---|---|
| `POST /api/gear` | `{"gear": "park" \| "drive"}` | Selects the gear. 409 for Drive during an emergency stop |
| `POST /api/heading` | `{"heading_deg": 90, "speed": 5}` | Drives on a heading at a speed [m/s], with no planner and no approval |
| `POST /api/estop` | none | Engages the emergency stop |
| `POST /api/estop/release` | none | Releases the emergency stop. The vehicle stays in Park |
| `POST /api/clear` | none | Drops the route and the pending route. 409 while the vehicle moves |

## Routes and zones

| Endpoint | Body | Effect |
|---|---|---|
| `POST /api/waypoints` | `{"frame", "closed", "points", "datum", "most_offset", "mode": "replace" \| "append"}` | Asks the planner for a route (see below) |
| `GET /api/pending` | | The preview of the route that waits, or `{"pending": false}` |
| `POST /api/approve` | none | Gives the pending route to the vehicle. 409 when no route waits |
| `POST /api/reject` | none | Drops the pending route and gives it back for editing. 409 when no route waits |
| `POST /api/auto_approve` | `{"auto_approve": true \| false}` | Sets auto-approve |
| `POST /api/preset` | `{"name": "slalom"}` | Puts the vehicle at the start of a preset course, with no planner and no approval |
| `GET /api/course` | | The course that the vehicle follows |
| `GET /api/zones` | | The zones and their version |
| `POST /api/zones` | `{"frame", "zones": [{"name", "kind": "keep_out" \| "keep_in", "boundary": [[x, y], ...]}]}` | Replaces all zones, also while the vehicle drives |

`POST /api/waypoints` answers before the route is planned. The frames of the stream then give `planning`, and after that
`pending`, a new course or `planner_error`. [Coordinate frames](coordinate-frames.md) gives the format of the points. With
the frame `wgs84`, points and corners are latitude and longitude in degrees. A route never
moves the datum: each point keeps its place on the earth. `most_offset` [m] is optional: how far the vehicle can go beside
this route onto cheaper ground, when that is less than the vehicle allows. 0 keeps it on the route.

In the frames, `guidance.shift` gives the `corridor` of the route [m], the present `offset` [m, positive to the left] and
the `path` that the vehicle follows beside its route, or null. The preview of a route has its `corridor`.

## The world

| Endpoint | Body | Effect |
|---|---|---|
| `GET /api/terrain`, `GET /api/surface` | | The active terrain or surface |
| `POST /api/terrain`, `POST /api/surface` | `{"name": "ridge"}` | Selects a preset |
| `POST /api/elevation` | `{"origin_x", "origin_y", "spacing", "columns", "rows", "heights"}` | Puts a grid of heights on top of the terrain. `"extend": true` adds ground around the same place. `{"clear": true}` removes the grid |
| `POST /api/datum` | `{"datum": [lat, lon]}` | Moves the datum. The vehicle and the course keep their place in `map` |
| `POST /api/teleport` | `{"position": [lat, lon], "elevation": {grid}}` | Puts the vehicle at rest at another place. The elevation is optional |
| `GET /api/costmap` | | The map of the planner |
| `GET /api/local_costmap` | | The local map of the guidance. `frame` is where its grid lies in `map`: x, y and yaw |

## The session

| Endpoint | Body | Effect |
|---|---|---|
| `POST /api/vehicle` | `{"name": "f150"}` | Selects a vehicle and its drive. The names are in the answer of `GET /api/knobs`: `x_maxx_guided` is the X-Maxx behind its autopilot, and `x_maxx_mujoco` and `x_maxx_guided_mujoco` are the same two on MuJoCo. `f150_mujoco` is the F-150 on MuJoCo |
| `GET /api/knobs` | | The knobs with their values, and the lists for the menus |
| `POST /api/knobs` | `{"w_lateral": 10}` | Sets one or more knobs |
| `GET /api/config` | | The configuration with the knob edits, as an overlay |
| `GET /api/sensor_sets` | | The sensor sets |
| `POST /api/sensor_set` | `{"name": "rtk"}` | Selects a sensor set |
| `POST /api/sensors` | `{"sensor": "gnss", "on": false}` | Switches `gnss`, `imu`, `compass`, `wheel_speed`, `steering`, `drive` or `navigation_filter`. 400 for a sensor that the vehicle does not have now |
| `POST /api/action` | `{"action": "pause"}` | `pause`, `resume`, `toggle_pause`, `step`, `reset` or `disturb` |
| `GET /api/stream` | | Telemetry frames as server-sent events, about 30 each second |

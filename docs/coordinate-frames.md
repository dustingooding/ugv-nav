# Coordinate frames and lat/lon waypoints

The frames follow the ROS conventions: REP-103 for axes, REP-105 for frame names.

| Frame | Meaning | Used for |
|---|---|---|
| `wgs84` (`earth`) | latitude/longitude on the WGS-84 ellipsoid (ECEF internally) | waypoint input, telemetry |
| `map` | east-north-up plane tangent to the ellipsoid at a datum: x = east, y = north [m], yaw counter-clockwise from east | planning, control, simulation, drawing |
| `odom` | the plane in which the pose drifts but never jumps | the local map: the ground that the vehicle sensed or learned |
| `base_link` | the vehicle reference point (rear axle for the Ackermann, center for the skid-steer) | vehicle state |

Planning, control and simulation all run in `map`. `control::MapFrame` (`control/geodesy.hpp`) is the only
translation between `wgs84` and `map`. It converts exactly through ECEF. Within a few kilometers of the datum, horizontal
distances on the tangent plane match those on the ellipsoid to millimeters. The ellipsoid falls away below the plane, by
about 0.7 m at 3 km. The position in `map` can jump when a GNSS fix corrects the
estimate, as REP-105 allows. The estimate also states where the frame `odom` lies in `map`
(`StateEstimate::odom_to_map`): in `odom` the pose drifts but never jumps, and a jump in `map` changes only that
transform. The controller steers by a transform that eases to the new one (`PoseSmoother`). The progress, the zones and
the planner use the estimate in `map`. The cells of the local map are fixed in `odom`, so the ground that the vehicle
sensed or learned stays beside it when the position in `map` jumps.

Waypoints can be in either frame. The `POST /api/waypoints` body and `--waypoints FILE` use the same format (see
[`examples/`](../examples)):

```json
{ "frame": "map",   "closed": true,  "points": [[0, 0], [40, 0], [55, 20]], "datum": [40.0, -105.0] }
{ "frame": "wgs84", "closed": false, "points": [[40.0, -105.0], [40.0, -104.9997]] }
```

These rules set the datum:

- The default datum is a clearing above Beaver Brook, northwest of Upper Beaver Meadows in Rocky Mountain National Park.
  `--datum LAT,LON` overrides it. `POST /api/datum {"datum": [lat, lon]}` moves it, and the course stays at the same
  place in `map`.
- A route never moves the datum. The server converts each point to the map that the vehicle is on, so the point keeps its
  place on the earth. `wgs84` points are places on the earth, whatever `datum` the request states. For `map` points,
  `datum` is the origin that they are measured from. Without it, they are on the map of the vehicle.
- A headless `--waypoints` or `--mission` run starts at the first point of its first route, so its map can go there. It
  uses the `datum` of that route if there is one. When a `wgs84` point is more than 20 km from the default datum, the
  first point becomes the datum.
- A teleport moves it with the vehicle. In the UI, paste `latitude, longitude` in decimal degrees into the toolbar and
  press *Teleport*. The vehicle is then at rest at that place, in Park and heading east, on the real elevation of the
  ground there. A teleport removes the route and the zones, and the vehicle forgets the ground that it learned. An
  emergency stop stays engaged. When the
  elevation does not load, the UI says so and the ground is that of the terrain preset. The endpoint is
  `POST /api/teleport {"position": [lat, lon], "elevation": {grid}}`, with the grid of `/api/elevation` or none. On
  ground steeper than about 70% the brakes do not hold the F-150, so it slides.

With real elevation on the map (*Load elevation* or *Teleport*), the UI loads more of it before it sends a route that
leaves the loaded area, and when the vehicle comes near the edge. An area is at most 10 km long. Past its
edge, the ground keeps the height of the edge. The terrain preset lies on top of the real elevation everywhere, also past
the edge.

In the UI, *Enter coordinates* opens a panel for points in either frame. The panel starts with the active course,
converted to the selected frame. The readout shows the latitude and longitude of the vehicle.

```sh
out/build/gcc-release/src/vehicle_sim --headless --waypoints examples/wgs84_s_curve.json
```

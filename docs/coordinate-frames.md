# Coordinate frames and lat/lon waypoints

The frames follow the ROS conventions: REP-103 for axes, REP-105 for frame names.

| Frame | Meaning | Used for |
|---|---|---|
| `wgs84` (`earth`) | latitude/longitude on the WGS-84 ellipsoid (ECEF internally) | waypoint input, telemetry |
| `map` | east-north-up plane tangent to the ellipsoid at a datum: x = east, y = north [m], yaw counter-clockwise from east | planning, control, simulation, drawing |
| `base_link` | the vehicle reference point (rear axle for the Ackermann, center for the skid-steer) | vehicle state |

Planning, control and simulation all run in `map`. `control::MapFrame` (`control/geodesy.hpp`) is the only
translation between `wgs84` and `map`. It converts exactly through ECEF. Within a few kilometers of the datum, horizontal
distances on the tangent plane match those on the ellipsoid to millimeters. The ellipsoid falls away below the plane, by
about 0.7 m at 3 km. The project has only these frames. The simulation has no odometry
drift, so an `odom` frame is the identity and is not modeled.

Waypoints can be in either frame. The `POST /api/waypoints` body and `--waypoints FILE` use the same format (see
[`examples/`](../examples)):

```json
{ "frame": "map",   "closed": true,  "points": [[0, 0], [40, 0], [55, 20]] }
{ "frame": "wgs84", "closed": false, "points": [[40.0, -105.0], [40.0, -104.9997]], "datum": [40.0, -105.0] }
```

These rules set the datum:

- The default datum is a clearing above Beaver Brook, northwest of Upper Beaver Meadows in Rocky Mountain National Park.
  `--datum LAT,LON` overrides it. `POST /api/datum {"datum": [lat, lon]}` moves it, and the course stays at the same
  place in `map`.
- `wgs84` waypoints use the `datum` of the request if it has one. Otherwise they use the current datum.
- If a point is more than 20 km from the datum, the datum moves to the first point. The vehicle then restarts at the
  start of the course, with no preview and no approval. An appended route cannot move the datum.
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

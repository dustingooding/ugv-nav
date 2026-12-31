# Configuration files

Every vehicle, terrain, surface and scenario, and the simulation settings, are files in `config/`. Change them, or add
a file, and run again: no rebuild. The files are JSON with `//` and `/* */` comments. Values are in SI units (m, s, rad).
Only geodetic coordinates (`datum`, `wgs84` points) are in degrees.

```
config/settings.json      the session (vehicle, terrain, surface, datum, ...) and the simulation (timing, noise, seed)
config/vehicles/NAME.json one vehicle: plant, actual_plant, sprung_body, model, mpc, ground_estimator, state_estimator, speed_profile, guidance, drive (see f150.json)
config/terrains/NAME.json one height field          config/surfaces/NAME.json  one friction field
config/scenarios/NAME.json one course, in the waypoint file format
config/zone_sets/NAME.json one set of keep-in and keep-out zones
config/sensor_sets/NAME.json the sensors of the vehicle and their errors (--sensors NAME; default perfect; visualizer: rtk)
config/overlays/          example overlays (not loaded unless named with --config)
```

The name of a file is the name of its preset: a new file `config/vehicles/heavy_truck.json` gives
`--vehicle heavy_truck` and a new entry in the UI. A vehicle file states the true vehicle (`plant`). The controller's own
copies of plant values (its model geometry, limits, nominal grip, tire stiffness and axle or side layout) follow the
plant unless the file states them, so a plant/model mismatch is one stated value. The planner and the state estimator
follow the plant too. To drive a vehicle that differs from what all of them know, state the differences in
`actual_plant`, a section of the same shape as `plant` that only the simulation reads. The overlays
`vehicle_heavier.json` and `vehicle_lighter.json` do this for the errors of a rough identification.

`plant_model` in the settings, or `--plant`, selects what simulates the vehicle: `built_in` (default), or `mujoco`, a body
on four sprung wheels that can tip. `mujoco` needs the section `sprung_body` in the vehicle file: the wheels, and how far
the body leans per m/s². The F-150 and the X-Maxx have it. Only an Ackermann vehicle can have it.
`solid_rear_axle` in its `wheels` puts the rear wheels on one rigid axle. Without it, each wheel has its own spring.

`type` in a vehicle file is the kind of steering: `ackermann` or `skid_steer`. It is not the name of a vehicle.

## Layers

Layers apply in this order, each over the one before:

1. `config/` (or `--config-dir DIR`)
2. `--config FILE`, repeatable: an overlay of the same shape that holds only what it changes
3. `--set PATH=VALUE`, repeatable: one value at a dotted path
4. the session flags (`--vehicle`, `--terrain`, `--control-rate`, `--drive`, `--plant`, ...)
5. the UI knobs, at run time

```sh
vehicle_sim --headless --vehicle x_maxx --config config/overlays/x_maxx_heavy_payload.json
vehicle_sim --headless --set vehicles.f150.mpc.weights.turn_rate=8 --set simulation.noise.position=0.05
vehicle_sim --vehicle x_maxx --set vehicles.x_maxx.plant.body.mass=13 --dump-config   # every resolved value
curl -s http://127.0.0.1:8080/api/config > tuned.json   # the session with the knob edits, as an overlay
```

A key that names no setting, or a value of the wrong type, is an error that names its full path, for example
`vehicles.x_maxx.plant.body.mas: unknown key`. The `config` column of the `--summary` CSV names the `--config-dir`,
the overlays and the `--set` assignments of the run. It does not name the session flags. The vehicle with its drive, the
scenario, the terrain, the surface and the timing have their own columns. No column names the sensor set.

`--seed N` is the same as `--set simulation.seed=N`, applied last.

## Scenarios

`s_curve`, `circuit`, `slalom`, `figure_eight`, `hairpins`. All are closed loops on one shared footprint. Its core band is
x 0..100 m and y 0..40 m. The outer waypoints reach x -11..110 m and y -10..50 m. Each terrain or surface preset lies
over the course. A headless run
ends after one lap and the first two waypoints of the next (`--laps N` for more, `--laps 0` to drive the whole
`--duration`).

## Vehicles

Each is modeled on a real vehicle, with its published specifications and marked estimates for the rest:
`f150` (default; a Ford F-150 SuperCrew 4x4 full-size pickup with an autonomy kit), `warthog` (a Clearpath Warthog,
a wheeled skid-steer UGV) and `x_maxx` (a Traxxas X-Maxx 8S, a 1/5-scale RC monster truck with an autonomy payload,
also driven behind an ArduRover autopilot with `--drive guided`). Only a vehicle with `drive.has_autopilot` can drive
guided.

## Terrains

`flat` (default), `rolling_hills`, `ridge`, `incline`, `crater`, `steep_hill`, `cliffs`. Each terrain
lies over the shared footprint, so a course runs through the terrain. `steep_hill` is steeper than the drive can climb
on most courses. The impasse check then reports the route as impassable, and the vehicle stops at the foot of the
climb. `cliffs` has a 4 m cliff south of the courses (an escarpment, with ramps at its ends). A route up or down the
cliff is impassable: the climb needs more energy than the vehicle has, and the drop tips it over.

The [traversability map](traversability.md) says what the vehicle makes of this ground.

## Surfaces

`dry`, `wet`, `ice`, `mud`, `ice_patches`, `mud_patches`, `stream`. See [Terrain and surface friction](terrain-and-friction.md).

# ugv-nav: MPC trajectory tracking for Ackermann and skid-steer

ugv-nav is guidance and low-level trajectory-tracking control for **Ackermann-steered** (car-like) and
**skid-steered** ground vehicles. It drives a simulated vehicle to a commanded heading and speed, or along a smooth
path through waypoints, over hills and slick ground.

![The visualizer: a pickup drives around a keep-out zone on real terrain](docs/images/visualizer.png)

*An F-150 above Beaver Brook in Rocky Mountain National Park, on real elevation. The operator gave a start and a goal,
and the planner found the way around the keep-out zone. Map © [OpenStreetMap](https://www.openstreetmap.org/copyright)
contributors.*

## Highlights

- **Model-predictive control.** Linear time-varying MPC, solved as a small dense quadratic program in the inputs
  with [merit](https://github.com/dustingooding/merit), which also checks each solution with proven code. One controller definition serves both vehicle types.
- **Local measurements only.** The controller holds no map. It predicts from the grade that it measures and the grip
  that it learns from wheel slip and slides.
- **Route planning on a traversability map.** The planner judges each route for the active vehicle, searches a way
  around lethal ground and keep-out zones, and puts the ground that the vehicle learns on its map.
- **Operator workflow.** Park and Drive, route preview and approval, zones that can change during the drive, and an
  emergency stop.
- **Real vehicles.** A Ford F-150, a Clearpath Warthog and a 1/5-scale Traxxas X-Maxx, which can also drive behind an
  ArduRover autopilot over MAVLink.
- **Browser visualizer and headless runs.** Live charts and tuning knobs in the browser, and scripted missions for
  tests.

## Quick start

The project uses C++23 (GCC 13), CMake and Ninja. On the development machine, they come from the
`ugv-nav` Spack environment ([spack.yaml](spack.yaml), activated by `.envrc`). [Build, test and CI](docs/development.md)
says what to do on another machine. CMake fetches the libraries.

```sh
direnv allow                       # or: source .envrc
cmake --preset=gcc-release
cmake --build --preset=gcc-release
ctest --preset=gcc-release

# Visualizer: open http://127.0.0.1:8080/, select a preset and press Drive
out/build/gcc-release/src/vehicle_sim

# Headless: prints the result of each waypoint; exit code 0 = objectives met
out/build/gcc-release/src/vehicle_sim --headless --scenario slalom
```

[Build, test and CI](docs/development.md) has more headless examples and the test sweeps.

## Documentation

| Page | Contents |
|---|---|
| **Use** | |
| [Visualizer](docs/visualizer.md) | The world view, controls, charts, HUD, zones and sensors |
| [Operator workflow](docs/operator-workflow.md) | Gear, routes, approval, emergency stop, scripted missions |
| [HTTP endpoints](docs/http-api.md) | The endpoints of `vehicle_sim` and the telemetry stream |
| [Configuration files](docs/configuration.md) | The files in `config/`, overlays, and the vehicle, terrain and scenario presets |
| [Coordinate frames](docs/coordinate-frames.md) | `map` and `wgs84` waypoints, the datum, teleport and real elevation |
| [Tuning knobs](docs/tuning.md) | Each knob and its effect, and things to try |
| [Batch runs](docs/batch-runs.md) | Many headless runs in one process, with JSON results, for parameter tuning |
| **How it works** | |
| [Architecture](docs/architecture.md) | C4 diagrams: context, containers, components, code, control cycle, routes, stops, libraries, deployment |
| [Terrain and surface friction](docs/terrain-and-friction.md) | Grade, grip and sliding, in the plant and in the prediction |
| [Traversability map, zones and route search](docs/traversability.md) | Lethal ground, keep-in and keep-out zones, learned ground |
| [MPC formulation](docs/mpc-formulation.md) | The models, the reference and the quadratic program |
| [Results and modeling limitations](docs/results-and-limitations.md) | Tracking errors, solve times, and what the models leave out |
| **Develop** | |
| [Build, test and CI](docs/development.md) | Presets, test sweeps, compiler cache, GitHub Actions |
| [Source layout](docs/source-layout.md) | The libraries, their parts and the concepts that compose them |
| [Design and reconstruction guide](DESIGN.md) | The algorithms and the reasons for the decisions |
| [State estimator comparison](docs/filter-comparison.md) | Our navigation filter against FusionCore |

# Batch runs

`vehicle_sim --batch FILE` does many headless runs in one process and prints one line of JSON for each. It is the interface
for a program that tunes parameters: the program proposes values, the simulator drives with them, and the program scores
the results. The optimizer and its score are not part of this repo.

```bash
out/build/gcc-release/src/vehicle_sim --batch examples/batch.json --jobs 8 > results.jsonl
```

`--config-dir`, `--config`, `--set` and `--seed` give the configuration that all runs share. The other options do not go
with `--batch`. `--jobs N` sets how many runs go at the same time (default 1). The results do not depend on it.

## The batch file

A JSON list with one object for each run. Comments are allowed, as in the [configuration files](configuration.md). All
members are optional:

| Member | Meaning |
|---|---|
| `name` | Text that comes back in the result |
| `set` | Configuration values by their dotted path, for example `{"vehicles.f150.mpc.grip_margin": 0.8, "terrain": "ridge"}`. They win over the shared configuration. `--dump-config` lists all paths |
| `scenario`, `waypoints`, `mission`, `heading`, `speed`, `laps`, `duration`, `csv` | As the command line options with these names. The paths of files start at the working directory |

The vehicle, the terrain, the surface, the sensor set and the drive are configuration values too: `vehicle`, `terrain`,
`surface`, `sensor_set`, `plant_model`, `vehicles.x_maxx.drive.kind`. A run of a [mission](operator-workflow.md) needs a `duration` that is
long enough for all its steps.

## The results

The lines come in the order of the batch, each as soon as its run and all runs before it end.

| Key | Meaning |
|---|---|
| `run`, `name` | The index of the run in the batch, from 0, and its name when it has one |
| `error` | Why the run could not start. The line then has no other result |
| `vehicle`, `scenario`, `terrain`, `surface`, `sensor_set`, `seed` | What ran |
| `result` | `PASS` or `FAIL`, as in the headless report |
| `route_traversable` | Whether the planner judges the route traversable. `null` for a mission and for a heading |
| `simulated_s` | The simulated time at the end of the run |
| `max_lateral_m`, `rms_lateral_m`, `max_speed_error_mps` | The errors of the true vehicle over the run |
| `waypoints_passed`, `first_lap_s` | On the last route. `first_lap_s` is `null` without a full lap |
| `solver_failures`, `emergency_stopped` | Failed solves and [rejected solutions](#check-the-qp-solutions), and whether an emergency stop was latched at the end |
| `qp_check` | What the [check of the QP solutions](#check-the-qp-solutions) found. `null` when it is off |
| `rolled_over` | Whether the vehicle rolled over. The run then ends there as `FAIL`. Only a vehicle on MuJoCo can roll over |

Solve times are not in the results: runs that go together slow each other down. For more than these values, for example the
jerk, give the run a `csv` file.

The exit code is 0 when every run ran, passed or not, 1 when some could not start, and 2 when the batch file or the shared
configuration has an error. Then nothing runs.

## Check the QP solutions

The proven checker [merit](https://github.com/dustingooding/merit) checks each solution of the QP solver. The controller
does not use a rejected solution: it brakes gently, as after a failed solve. Thus `solver_failures` also counts the
rejected solutions, and rejections without a break for the solver failure time (0.5 s) engage the emergency stop.

To turn the check off, set `vehicles.<vehicle>.mpc.qp_check.enabled` to `false`. This also turns off the protection: the
vehicle then drives on each point of the solver, also on one at the cap on the iterations, which is not the optimum and
can break limits. The key `qp_check` of a result has these members:

| Member | Meaning |
|---|---|
| `checked`, `rejected` | The number of solutions |
| `longest_rejected_run` | The most rejected solutions one after the other |
| `by_status` | The number of solutions for each status of the solver and each result of the checker |
| `solved_largest_residual_squared`, `solved_largest_move`, `solved_largest_distance` | The largest values of the solutions that the solver calls solved. The [theory of merit](https://github.com/dustingooding/merit/blob/main/docs/theory.md) defines them |

`mpc.qp_check.move` and `mpc.qp_check.distance` are the tolerances. The headless report has a line for the check, and the
`csv` file has the values of each control cycle. A cycle that solves no QP has none. The time of the check
counts in the compute time of the controller, and the headless report also shows it alone.

## Tuning with it

- **Tune the controller, not the world.** Values under `plant`, the noise and the ground define the test. See
  [Tuning knobs](tuning.md) for the values with ranges, and for `least_grip`, which must stay as it is.
- **Compare on the same noise.** Use the same list of `simulation.seed` for each candidate. With the sensor set `perfect`
  and no noise, the seed changes nothing.
- **Watch `route_traversable`.** Some values, such as `grip_margin`, change the verdict of the planner. A candidate must not
  win because the planner refuses a hard route.
- **Check the winner with the sweeps** (see [Build, test and CI](development.md)) before its values go into `config/`.

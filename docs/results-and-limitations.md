# Results and modeling limitations

## Results (default tuning, headless)

The table gives the maximum and RMS cross-track error over a 120 s run on dry ground. Each run met every waypoint within
tolerance, except the runs marked (*).

| Vehicle | Scenario | flat | rolling_hills | ridge | crater |
|---|---|---|---|---|---|
| F-150 | s_curve | 0.15 / 0.05 m | 0.30 / 0.09 m | 0.26 / 0.09 m | 0.21 / 0.06 m |
| F-150 | circuit | 0.06 / 0.02 m | 0.25 / 0.06 m | 0.11 / 0.04 m | 0.09 / 0.03 m |
| F-150 | hairpins (*) | 0.20 / 0.05 m | 0.25 / 0.09 m | 0.21 / 0.05 m | 0.20 / 0.08 m |
| Warthog | s_curve | 0.10 / 0.03 m | 0.17 / 0.06 m | 0.14 / 0.05 m | 0.12 / 0.04 m |
| Warthog | circuit | 0.03 / 0.01 m | 0.12 / 0.04 m | 0.06 / 0.02 m | 0.07 / 0.03 m |
| Warthog | hairpins | 0.13 / 0.03 m | 0.23 / 0.09 m | 0.14 / 0.03 m | 0.14 / 0.06 m |

- (*) The hairpins are too tight for the F-150. It misses two of the ten waypoints on each lap, by about 1.8 m on flat
  ground. The planner reports the route as impassable, and `tests/sweep_expectations.txt` expects this.
- The Warthog cruises at 3.5 m/s, and the F-150 at 8 m/s. This explains most of the difference in error.
- A Warthog pivot to 120° at 0 m/s has no translation. It overshoots by about 8° and settles in about 4 s.
- [DESIGN.md](../DESIGN.md) §12 describes how the solve time is measured. A headless run prints its own solve times.

## The X-Maxx on MuJoCo

`--plant mujoco` gives the truck four single wheels on springs, with tires that need a slip angle to pass a side force.
The controller does not predict this slip angle. The largest cross-track error on flat, dry ground:

| Drive | s_curve | circuit | slalom | figure_eight | hairpins |
|---|---|---|---|---|---|
| Direct | 0.19 m | 0.05 m | 0.21 m | 0.17 m | 0.18 m |
| Guided | 0.12 m | 0.09 m | 0.28 m | 0.11 m | 0.12 m |

With the expectations of the sweeps, which are those of the axle model, 407 of 420 drives of the truck give the expected
result on MuJoCo. The other 13 do not complete their lap in time:

- Seven are on `rolling_hills` or `crater`, on wet or muddy ground. The slip angle of the tires reads as a slide, so the
  learned grip is too low and the plan holds the vehicle. With very stiff tires in the simulated truck, all seven complete
  their lap.
- Six are the `slalom` on `steep_hill`. On the climb of about 33%, the learned grip falls below what the climb needs. The
  truck then crawls, turns across the slope and slides off its path.

## The F-150 on MuJoCo

The F-150 has springs at its front wheels and a solid rear axle. Its tires are about three times as stiff as those of the
X-Maxx. The largest cross-track error on flat, dry ground is 0.17 m on `s_curve`, 0.11 m on `circuit`, 0.43 m on `slalom`
and 0.13 m on `figure_eight`.

With the expectations of the axle model, 254 of 269 missions, sweep and sensor drives give the expected result on MuJoCo.
No drive rolls over. The other 15:

- Ten are on `crater`, `rolling_hills` or `incline`, nine of them on `crater` or on mud, all with perfect sensors. The
  estimator reads the grip from the slip of the tires. For these stiff tires that slip is only 0.1 to 0.6%, and the
  perfect sensors claim an error of 0.05%. The rolling resistance acts in the wheels, so the tires pass another force than
  the drive that the estimator compares with the slip. The learned grip then falls while the tires grip. Of the five of
  these drives that ran with almost no rolling resistance, all complete their lap. With the sensors `rtk`, nine of the ten complete
  their lap with each of three seeds, and the drive on ice with two of them.
- Two are the `slalom` on `steep_hill`. The learned grip falls below what the climb of 33% needs, as for the X-Maxx. The
  drive is also marginal on the axle model.
- `learned_ice` slides off its route on the ice, as on the axle model, and then stops 3.9 m beside it.
- `s_curve` on ice with `rtk_degraded` is marginal: 5 of 12 seeds fail. On the axle model none does.
- `stream` completes, but learns a grip of 0.20 and not the expected 0.30 to 0.39. The value changes much with the rolling
  resistance.

In a hard turn at 14 m/s, the truck slides on dry ground. At 20 m/s, a sudden turn on dry ground can roll it over. The
planner drives at 8 m/s with at most 1.6 m/s² to the side. The simulated truck has no anti-roll bar, so its body leans by
0.018 rad per m/s², about twice the guess for the real one.

## Modeling limitations

These are the limitations of the default plants. On MuJoCo (`--plant mujoco`), a truck has four single wheels, tips, and
slides back down a slope that is too steep.

- **Lumped contacts.** Each plant is a rigid body on a few contacts, not on single wheels. An Ackermann axle is one
  contact, with load transfer between the axles but not between the left and right wheels. A skid-steer side is one
  patch with a front and a rear half, and the load moves between the halves and the sides.
- **No tipping in motion.** The body tilts on its suspension, which moves the IMU and the GNSS antenna, but the tire
  loads do not use this tilt. The vehicle cannot tip over. The planner has a static check that refuses slopes
  that would tip it.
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
- **Skid-steer pivots overshoot.** A large pivot at zero speed overshoots by about 8° before it settles, because the
  model has no side lag. A higher turn-rate weight gives less overshoot and a slower turn.
- **No computation delay by default.** The command applies in the same control period as its measurement. The options
  `--sensing-delay` and `--actuation-delay` add delays, but the controller does not predict over them.

# Results and modeling limitations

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
  `powersave` CPU governor, which slows these times by about 2× (see [DESIGN.md](../DESIGN.md) §12).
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

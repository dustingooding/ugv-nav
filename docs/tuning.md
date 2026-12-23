# Tuning knobs

Both vehicles have these knobs. Each vehicle type keeps its own values.

| Group | Knob | Effect |
|---|---|---|
| MPC horizon | Horizon steps N, prediction step | Look-ahead = N·dt (default 3 s). A longer look-ahead is smoother and sees corners sooner, with more compute |
| | Control period | How often the controller solves the QP (default 20 Hz) |
| | SQP iterations | Linearizations per solve. More iterations help on aggressive maneuvers |
| Cost weights (log sliders) | Lateral / longitudinal / heading / speed | Tracking stiffness for each error |
| | Acceleration / turn effort | Penalty on deviation from the feedforward. A higher value is gentler, with more lag |
| | Jerk / turn rate | Smoothness. The turn-rate weight is the main damping knob for weaving |
| | Terminal factor | Extra weight on the end of the horizon. It improves stability for short horizons |
| Actuator limits | Accel, decel, top speed | Hard limits for both the plant and the QP |
| True vehicle | Sensor noise σ (position, heading, speed, IMU acceleration, gyro, wheel speed) | Measurement noise that the controller sees |
| Guidance | Cruise speed, max lateral accel, profile accel/decel, waypoint tolerance | The shape of the speed profile, and the distance that counts as "achieved" |
| | Soft-limit violation | Slack penalty on soft limits: speed range, and the skid-steer side speeds |
| True vehicle | Mass, rolling resistance, drag area, traction μ, max drive power | Body physics. The controller uses the same values |
| Terrain | Height scale, surface grip scale, *Terrain-aware prediction* | Scale the selected terrain and the surface grip. Turn off the grade knowledge of the controller |
| QP solver | Max ADMM iterations, tolerance | Accuracy against solve time |
| Simulation | Time scale | 0.1× to 5× real time |

Knobs for one vehicle type:

| Vehicle | Knob | Effect |
|---|---|---|
| Ackermann | Model wheelbase | The wheelbase that the controller uses. Set it different from the true wheelbase to study model mismatch |
| | Max steering angle / rate | Hard limits for both the plant and the QP |
| | True wheelbase, steering lag τ, drive/brake lag τ | Plant dynamics that the controller does not model |
| Skid-steer | Model track width | The track width that the controller uses in the side-speed limits |
| | Max side speed, max yaw rate | Hard limits for both the plant and the QP |
| | Max yaw acceleration | The turn-rate limit of the MPC |
| | True track width, side drive lag τ, side acceleration limit | Plant dynamics that the controller does not model |
| | Turn efficiency | The fraction of the commanded yaw rate that the sides achieve (slip). A value below 1 is a model mismatch that the MPC must reject |

Things to try:

- Raise *Steering lag τ* to 0.5 s. The vehicle starts to weave. To recover, raise the *steering rate* weight or make the
  horizon longer.
- Set *Model wheelbase* 30% off the true value. The vehicle still tracks, with a small curvature bias.
- Decrease *lateral* to 0.1. The vehicle cuts corners.
- Decrease *Horizon steps* to 5. The vehicle overshoots on hairpins.
- Terrain `ridge`, heading mode east at 8 m/s: toggle *Terrain-aware prediction* and watch the speed chart.
- Terrain `steep_hill`: the planner stops the vehicle at the foot of the climb, and the QP stays feasible.
- Skid-steer: decrease *Turn efficiency* to 0.6. Turns lag at first, then feedback closes the gap.
- Skid-steer: in heading mode, set the speed to 0 and select a new heading. The vehicle pivots in place.
- Skid-steer: decrease *Max side speed* toward the cruise speed. The MPC slows in corners to give the sides the speed
  difference that a turn needs.
- Surface `ice`, Ackermann on the `slalom`: the vehicle starts gently, learns the low grip from the wheel slip, and
  plans its corners within that grip.
- Surface `ice_patches` over a scenario: watch the grip and lateral slip readout as the vehicle crosses a blue patch.
- Surface `mud`: the skid-steer meets high rolling resistance. The disturbance estimator learns the load.
- A side slope (`incline`) with a low *Surface grip scale*: the pull of the slope uses part of the grip, so the planner
  corners more slowly.

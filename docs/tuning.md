# Tuning knobs

These knobs are in the *Tuning knobs* panel of the [visualizer](visualizer.md), in these groups. Each one is also a value in
the [configuration files](configuration.md).

Most knobs belong to the active vehicle, and each vehicle keeps its own values. The knobs marked (session) are shared by
all vehicles.

| Group | Knob | Effect |
|---|---|---|
| MPC horizon | Horizon steps N, prediction step | Look-ahead = N·dt (default 3 s). A longer look-ahead is smoother and sees corners sooner, with more compute |
| | Control period (session) | How often the controller solves the QP (default 20 Hz) |
| | SQP iterations | Linearizations per solve. More iterations help on aggressive maneuvers |
| | Terrain-aware prediction (session) | 0 takes the grade out of the prediction of the controller. The plant still drives on the terrain |
| Cost weights (log sliders) | Lateral / longitudinal / heading / speed error | Tracking stiffness for each error |
| | Acceleration / turn effort | Penalty on deviation from the feedforward. A higher value is gentler, with more lag |
| | Jerk / turn rate | Smoothness. The turn-rate weight is the main damping knob for weaving |
| | Terminal factor | Extra weight on the end of the horizon. It improves stability for short horizons |
| | Soft-limit violation | Slack penalty on the soft limits: the speed range, the friction polygon, and the side speeds of a skid-steer |
| Actuator limits | Max acceleration, max deceleration, top speed | Hard limits for both the plant and the QP |
| True vehicle | Noise σ (session): position, heading, speed, IMU acceleration, gyro, wheel speed | Measurement noise of the sensor set `perfect`, and of the autopilot in guided drive. The other sensor sets state their own errors |
| | Mass, rolling resistance, drag area, traction μ, max drive power | Body physics of the plant. See below for what the controller takes over |
| Terrain | Height scale, surface grip scale (session) | Scale the selected terrain and the surface grip |
| Traversability cost | Risk on uncertain ground (session) | 0: a cell of the map costs as its best estimate. Above 0, it costs as ground that is this many standard deviations worse in slope, grip and rolling resistance. A higher value keeps route search away from ground that is not well known |
| | Grip, drag of unknown ground (session) | What the planner assumes where no map, sensor or drive tells of the ground, as multipliers. The default is wet ground |
| Guidance | Cruise speed, max lateral accel, profile acceleration/deceleration, waypoint tolerance | The shape of the speed profile, and the distance that counts as "achieved" |
| | Cross-track deadband, recovery distance, recovery speed floor | Within the deadband, the vehicle drives at the full profiled speed. Past it, the speed falls over the recovery distance to the floor, a fraction of the profiled speed. A correction of the position larger than the recovery distance is not smoothed |
| | Margin to lethal ground and zones | How far short of lethal ground or a zone the vehicle stops. Two standard deviations of its position add to it |
| | Position σ that slows, position σ that stops | In dead reckoning, the vehicle slows from the first deviation on, and stops at the second. Keep the second above the first |
| | Brake reaction time | How long the vehicle takes to swing from the drive to the brakes. A stop short of a zone or of lethal ground starts earlier by the distance that it covers in that time |
| | Better ground sensed, better ground learned, worse ground found: share for the speed | How much the ground that the vehicle found moves the planned speed away from the ground of the map. 0: the plan uses the map. 1: the plan uses what the vehicle found. Learned grip can read too high, so more than 0 for better learned ground is a risk on ice |
| | Shift: cheaper ground beside the path | 1: the vehicle can go beside its route. The checkbox *cheaper ground* sets the same value |
| | Shift: most beside the path, share of the waypoint tolerance | How far a vehicle with `guidance.shift.enabled` goes beside its route for [cheaper ground](traversability.md#cheaper-ground-beside-the-route), in general and at a required waypoint. The shift knobs do nothing while the switch is off |
| | Shift: how much worse the path must be, least confidence of the ground, least gain, price of 1 m beside the path | When a shift is worth it. Higher values keep the vehicle on its route more |
| | Shift: ground assumed past the local map, share of the lateral limit | How far past the local map the vehicle counts on the ground to go on, and how sharply it goes to the side |
| Grip learning | Grip margin | The share of the learned grip that the controller uses, and the share of the map's grip that the planner lets the drive use. See below |
| | Shortfall time constant τ | How quickly a cornering shortfall lowers the learned grip. A slide that a sensor confirms lowers it at once |
| | Recovery rate after a slide | How quickly the learned grip rises again while no slide occurs |
| | Caution rate, probe rate, probe fraction | How quickly the vehicle trusts ground that it did not feel yet: at the probe rate while it uses at least the probe fraction of the learned grip, at the caution rate below that |
| | Slip angle margin (Ackermann) | How much larger than on a linear tire the slip angles can be before a missing turn counts as a slide. A higher value gives fewer false slides in corners and finds a real slide later |
| | Slip angle change τ (Ackermann) | The filter of the change of the slip angle at the start of a corner. A shorter one follows a quick steering, and passes more noise of the accelerometer |
| Command gate (guided) | Most yaw accel of a command, command timeout | How fast the yaw rate of the setpoints can change, and how old a command can be before the gate stops the vehicle. They work only behind an autopilot. Lower values than the shipped ones can change drives |
| Direct gate | Turn rate margin of a command | The most change of the commanded turn, as a multiple of the most steering rate. The F-150 and the X-Maxx have this gate in direct drive. At 1.0, the gate also cuts normal steering of the F-150 on dry ground |
| | Speed allowance, speed gain of the stop | How far the measured speed can be above the plan of the stop, and the braking that each m/s above that adds. They act only while the gate stops the vehicle |
| | Command and speed timeout | How old a command can be before the gate stops the vehicle, and how long a measured speed counts |
| Impasse evidence | Stall time, stall distance | Less progress than the stall distance in the stall time is evidence that the route cannot be made |
| | Slide growth | The growth of the cross-track error, at the recovery speed floor, that counts as a slide off the path |
| State estimator | Position gate (GNSS), wheel-speed gate | A fix or a wheel speed that is more than this many standard deviations from the estimate does not correct it. A narrow gate refuses good readings, a wide one lets multipath and wheelspin in. They act in direct drive with a sensor set other than `perfect` |
| QP solver | Max iterations | The cap on the changes of the active limits in one solve. The vehicle brakes gently when a solve comes to the cap, because the check rejects its solution. A low cap thus causes braking, and a high one permits longer solves |
| Simulation | Time scale (session) | 0.1× to 5× real time |

Knobs for one vehicle type:

| Vehicle | Knob | Effect |
|---|---|---|
| Ackermann | Model wheelbase | The wheelbase that the controller uses. Set it different from the true wheelbase to study model mismatch |
| | Max steering angle / rate | Hard limits for both the plant and the QP |
| | True wheelbase, steering lag τ, drive/brake lag τ | Plant dynamics that the controller does not model |
| | Center of mass ahead of rear axle, center of mass height, front brake share | Loads and braking of the two axles of the plant |
| Skid-steer | Model track width | The track width that the controller uses in the side-speed limits |
| | Max side speed, max yaw rate | Hard limits for both the plant and the QP |
| | Max yaw acceleration | The turn-rate limit of the MPC |
| | Side slip lead | How far the speed setpoint of the sides can lead the measured speed. It limits the wheel slip |
| | True track width, side drive lag τ, side acceleration limit | Plant dynamics that the controller does not model |
| | Side patch length, center of mass height | The contact of each side with the ground, and the loads on it |

**What a body knob changes.** The body knobs are mass, rolling resistance, drag area, traction and power.

- The plant, the prediction model of the controller and the checks of the planner use the new value at once.
- Two copies of the controller keep the values of the start-up: the nominal grip of the ground estimator, and the axle or
  side layout with its mass. The plant and the controller then disagree a little, as with a payload that is not declared.
- To change all copies, set the value with `--set` or in a file, and start again.

The center of mass, the brake share, the true wheelbase and the true track width belong to the plant. The controller does
not follow these knobs. The tip-over check of the planner uses the center of mass and the wheel positions.

**What the grip knobs change.**

- The planner judges climbs and descents with the grip margin. A lower margin can make a route impassable, and a higher
  one can make it passable with less in reserve.
- A vehicle with a `headroom` (the F-150: 1.2) learns more grip with time only when headroom times grip margin is above
  1. Below a grip margin of about 0.83, the F-150 can stay at the grip that it proved.
- A change of a knob for the learning (all but the grip margin) starts the grip estimate again: the vehicle forgets the
  grip that it learned.

**What the impasse knobs change.** They set when the guidance reports evidence. Each report asks the planner for a
verdict on the rest of the route. A vehicle that its plan holds in one place for the stall time also makes the planner
search for a way around. Fewer reports do not mean a better drive.

**What the estimator knobs change.** A change starts the state estimator again, which needs a vehicle at rest. Change them
while the vehicle stands.

The least grip (`ground_estimator.grip.least_grip`, 0.3 m/s²) is a safety floor and has no knob. A tuning run must leave
it as it is.

Things to try:

- Raise *Steering lag τ* to 0.5 s. The vehicle starts to weave. To recover, raise the *Steering rate* weight or make the
  horizon longer.
- Set *Model wheelbase* 30% off the true value. The vehicle still tracks, with a small curvature bias.
- Decrease *lateral* to 0.1. The vehicle cuts corners.
- Decrease *Horizon steps* to 5. The vehicle overshoots on hairpins.
- Terrain `ridge`, heading mode east at 8 m/s: toggle *Terrain-aware prediction* and watch the speed chart.
- Terrain `steep_hill`: the planner stops the vehicle at the foot of the climb, and the QP stays feasible.
- Skid-steer on the `s_curve`: raise *Side drive lag τ* from 0.15 s to 0.3 s. The largest lateral error doubles, and the
  vehicle still passes. At 0.5 s it misses waypoints.
- Skid-steer: in heading mode, set the speed to 0 and select a new heading. The vehicle pivots in place.
- Skid-steer: decrease *Max side speed* toward the cruise speed. The MPC slows in corners to give the sides the speed
  difference that a turn needs.
- Surface `ice`, Ackermann on the `slalom`: the vehicle starts gently, learns the low grip from the wheel slip, and
  plans its corners within that grip.
- Surface `ice_patches` over a scenario: watch the grip and lateral slip readout as the vehicle crosses a blue patch.
- Surface `mud`: the skid-steer meets high rolling resistance. The disturbance estimator learns the load.
- A side slope (`incline`) with a low *Surface grip scale*: the pull of the slope uses part of the grip, so the planner
  corners more slowly.

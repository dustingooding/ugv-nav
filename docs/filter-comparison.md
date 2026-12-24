# Our state estimator and FusionCore: a comparison

This page is the record of one measurement. It does not follow later changes of our filter.

- Measured 2026-12-23, with this repository at 63d2d4e and FusionCore at 94d4be0 (v0.5.1).
- The one result "with the wheel speed in our filter" is from the next commit, 61971eb.
- The code that ran the two filters side by side is not in this repository. The tests `[recorded_drive]` check only our
  filter.

**Question.** Is an open-source navigation filter better for this vehicle than `estimation::StateEstimator`?

**Answer.** No. We keep our own filter. It is more accurate on every sensor set, its stated uncertainty is true on dry
ground, and it shows wheel slip, which the controller needs to learn the grip of the ground. FusionCore was better at
one thing: it uses the wheel speed while there is no GNSS. We took that over.

## What was compared

[FusionCore](https://github.com/manankharwar/fusioncore) (Apache-2.0) is an unscented Kalman filter with IMU biases,
late fixes, standstill and no-side-slip readings. We used its core without ROS.

- 11 recorded drives of the simulated F-150, X-Maxx and Warthog: six on an s-curve on dry ground, flat and on hills; two
  Warthog slaloms, on ice (in a slide for 72% of the time) and on mud (up to 1 m/s of wheel slip); and three with a
  GNSS outage of 30 s.
- Three sensor sets (`config/sensor_sets/`): `rtk`, `rtk_degraded` and `low_cost`. Eight seeds of the sensor errors each.
- Both filters got the same readings at the same times, the same clock mapping, start, standstill decision and slide flag.
- FusionCore ran with its shipped parameters for a wheeled robot with RTK, and with parameters tuned for these sensors;
  with the wheel speed, and with only "no side slip".

The errors are root mean squares after the first 10 s. The pose NEES (normalized error squared) is 3 for a filter that
states its uncertainty correctly. More than 3 means that the filter is too certain.

## Results

The six s-curve drives, as the range over the drives. FusionCore is tuned and gets the wheel speed.

| Sensor set | Filter | Position [m] | Yaw [mrad] | Speed [cm/s] | Pose NEES (3) |
|---|---|---|---|---|---|
| `rtk` | ours | 0.015-0.016 | 2.7-5.2 | 0.6-0.8 | 3.0-3.9 |
| | FusionCore | 0.016-0.028 | 5.7-14.2 | 4.4-5.8 | 1.7-4.3 |
| `rtk_degraded` | ours | 0.28 | 3.2-6.4 | 1.3 | 2.9-4.3 |
| | FusionCore | 0.28-0.29 | 7.7-17.5 | 4.3-6.2 | 30-35 |
| `low_cost` | ours | 1.29 | 5.5-9.5 | 4.2-4.5 | 2.2-3.0 |
| | FusionCore | 1.47-1.52 | 22-29 | 7.6-9.9 | 90-102 |

With its shipped parameters, FusionCore is about as true to its uncertainty as ours (NEES 0.6 to 4.4), but less
accurate: 0.04 to 0.37 m on `rtk`, and 34 to 72 mrad of yaw.

The error of the wheel slip (wheel speed minus ground speed) on `rtk`, in cm/s:

| Drive | Ours | FusionCore, wheel speed | FusionCore, no side slip only |
|---|---|---|---|
| s-curves, dry | 5.1-7.6 | 2.8-4.9 | 6.0-10.0 |
| slalom, ice | 4.2 | 22.2 | 5.6 |
| slalom, mud | 3.5 | 34.1 | 4.7 |

On dry ground, most of our error is the unknown scale of the wheels. With the wheel speed, FusionCore takes a slip as
speed, so the slip is hidden where it matters.

A GNSS outage of 30 s, over the three drives and the three sensor sets, during the outage:

| Filter | Position [m] | Speed [cm/s] |
|---|---|---|
| ours, before it used the wheel speed | 0.41-1.87 | 8-25 |
| FusionCore, wheel speed | 0.73-3.48 | 5-11 |
| FusionCore, no side slip only | 26-54 | 260-675 |

With the wheel speed in our filter, on the same outages: position 0.28-1.40 m, speed 2-5 cm/s, and a pose NEES of 1.4
to 2.4 of 3. The filter uses the wheel speed for the motion only while no fix comes, and not in a slide or for 3 s after
one. So on ice and mud, where the slide flag stays on, an outage is as before. The tests `[recorded_drive][outage]`
check this.

CPU time on the development machine for one IMU reading and one fix: ours 4 and 26 µs, FusionCore 39 and 195 µs.

## Why ours is better here

- **It knows errors that stay.** It has states for the wandering part of the GNSS error and for the compass bias.
  FusionCore takes many fixes with the same error as many independent proofs, so it becomes too certain. A larger
  stated position noise did not cure this.
- **It uses each late reading at its own time.** FusionCore goes back in time only for a GNSS position, and then does
  only the IMU readings again, so it loses the other corrections since then. With all readings in order, its yaw error
  on the flat F-150 drive fell from 8.4 to 2.8 mrad. That part of the difference is late data.
- **It uses the GNSS velocity directly.** FusionCore has no input for it. Its ROS node turns the velocity into a wheel
  speed with the heading of the filter.

## Limits of this comparison

- **It favors our filter.** The simulated sensors have the error model that our filter is told. Real sensors do not.
- FusionCore was tuned by hand, on three of the compared drives. An expert may do better. With small process noise its
  gate for outliers locked the fixes out for good. With the tuned parameters and the wheel speed it also lost the
  position on mud: 7.1 m on `rtk_degraded`.
- The simulation has no multipath and no vibration. The Ackermann vehicles of the simulation do not slip sideways.
- Repeat the comparison on logs of the real truck, with the EKF3 of ArduPilot beside it.

Our own weak points: a yaw error of 22 mrad on mud on `rtk`, a pose NEES of 8.3 on ice on `low_cost`, and in an outage
on ice a pose NEES of 15 to 16 on each sensor set. In a slide without GNSS our filter is too certain.

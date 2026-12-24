# Source layout

```
src/control/              library control::control (namespace control): guidance and control, no I/O, no plant
  vehicle_state           shared 4-state / 2-input types and limit structs
  angles                  angle wrapping and unwrapping
  motion_model            MotionModel concept; generic RK4 step + discrete linearization (A, B, c)
  ackermann_model         kinematic bicycle (turn input = steering angle δ)
  skid_steer_model        unicycle (turn input = yaw rate ω) with coupled side-speed limits |v ± ωB/2| ≤ v_side
  geodesy                 MapFrame: wgs84 (lat/lon) <-> map (ENU meters) via ECEF; the only frame translation
  terrain                 height field: constant grade + Gaussian hills, analytic gradient, slope, in-plane gravity
  surface                 grip and rolling-resistance field; with_surface() gives the local body
  vehicle_body            point-mass longitudinal physics: road load (grade, rolling, drag), traction/power limits
  chassis                 vehicle geometry as poses in base_link; axle loads with load transfer; yaw inertia
  drivetrain              driven axles and center differential (open, limited-slip, locked): splits the drive
  terrain_aware_model     TerrainAwareModel<Kinematics>: wraps a kinematic model with terrain + body; a MotionModel
  disturbed_model         a MotionModel with a learned constant longitudinal load
  grip_estimator          learns the grip from slides and wheel slip, with caution on new ground
  disturbance_estimator   learns the unmodeled longitudinal load from the speed error
  ground_estimator        GroundEstimator<MotionModel>: the grip, the load and the turn response in one GroundEstimate
  path                    centripetal Catmull-Rom spline through waypoints, arc-length sampled; projection
  dubins                  shortest forward path between two poses at a turning radius
  motion_state            driving, stopping or holding: stop requests, their rank and the transition
  speed_profile           v(s) from cruise speed, lateral accel, grade, grip, drive swing; impasse check
  reference               heading/speed references; Course::reference_from(s) and the rejoining reference
  qp_solver               persistent RAII wrapper over OSQP (Eigen sparse in, status/solution/timing out)
  mpc_controller          MpcController<MotionModel>: QP assembly, SQP iterations, warm start, safe fallback
  waypoint_mission        progress along the course, laps, closest approach to each waypoint
  tracking_controller     ControlRequest/ControllerOutput and the TrackingController concept
  state_estimate          StateEstimate: the state with its covariance, status and age, and the ground slope
  local_ground            the estimated slope and its trend for the prediction models, and no map
  control_runtime         ControlRuntime: one cycle of guidance, ground estimator, controller and drive
src/mavlink/              library mavlink_link::link (namespace mavlink_link): the MAVLink messages of guided mode
  codec                   encoder, parser and decoders: guided setpoint, HEARTBEAT, ATTITUDE, SCALED_IMU,
                          LOCAL_POSITION_NED, WHEEL_DISTANCE, SERVO_OUTPUT_RAW; NED/FRD to ENU/FLU
  telemetry_receiver      the companion side: the latest of each message as the controller's measurement
src/estimation/           library estimation::estimation (namespace estimation): parts of the state estimator
  clock_mapping           local time of the stamps of a sensor's own clock, from the least delay of its samples
  vehicle_readings        readings of a compass, of a vehicle that stands still and of wheels with no side slip
  navigation_filter       error-state Kalman filter: IMU prediction, GNSS and vehicle readings, covariance
  slope_estimator         slope of the ground and its trend from the attitude, the suspension and the movement
  start_at_rest           start of the filter from the mean acceleration, a fix and a compass reading
  replaying_filter        uses late readings at their own time: snapshots of the filter and a bounded replay
  state_estimator         the estimate and the IMU reading from the readings as they arrive: clocks, standstill, start,
                          filter
  ring_buffer             queue of fixed size, with no allocation after construction
src/simulation/           library sim::simulation (namespace sim): the simulated vehicles and the closed-loop harness
  tire                    brush-model tire force: slip curve, sliding force, wheel spin and lockup
  surface_contact         frame of the ground under the vehicle: normal, forward and left directions
  wheeled_body            3D rigid body on wheels or side patches: grip as a lateral constraint, slides, yaw dynamics
  vehicle_plant           VehiclePlant concept for the "true" simulated vehicles
  ackermann_plant         steering and drive lags, limits, power, brake balance, two-axle rigid body, brake hold
  skid_steer_plant        side mixer: per-side lag, saturation, turn efficiency, surface contact
  autopilot_plant         Ackermann plant behind an ArduRover autopilot in guided mode: speed and yaw-rate loops
  autopilot_telemetry     the autopilot side: streams the telemetry messages at their rates
  mavlink_guided_link     the MAVLink link between the controller and the autopilot, with its CPU time
  closed_loop_simulation  ClosedLoopSimulation<VehiclePlant, TrackingController, Drive, Link>: ZOH control, plant at
                          physics rate; a direct link or MAVLink
  ground_truth_slope      the truth provider's slope and slope trend under the vehicle, for the state estimate
src/config/                vehicle_config (namespace config): strict JSON documents for the control-side parameters
src/app/                  app::support and the vehicle_sim executable (namespace app): settings loaded from config/,
                          knobs, scenarios, terrain + surface presets, waypoint input (map/wgs84), telemetry JSON,
                          HTTP/SSE server (std::variant over both simulation types), headless runner
config/                   the configuration files (see docs/configuration.md)
examples/                 waypoint files in the map and wgs84 frames
web/                      dashboard (plain HTML/CSS/JS, no build step), served by the executable
tests/                    Catch2 unit tests and closed-loop acceptance tests for both vehicles
```

Each library keeps its headers in `include/<namespace>/`, apart from its sources: for example
`src/simulation/include/sim/ackermann_plant.hpp`, included as `"sim/ackermann_plant.hpp"`. Guidance and control run on
the vehicle, so the control library does not see the simulation headers. The `guidance_tests` executable links only
the control library, and a test checks that the control library defines no simulation symbol.

Concepts compose all the parts:

- `MotionModel` is the prediction model of the controller. It supplies the derivative and Jacobians, the turn limits,
  the coupled linear limits, the curvature feedforward and the fallback turn command.
- `MpcController<Model>` has one definition. The library instantiates it explicitly for `AckermannModel` and
  `SkidSteerModel` and their wrappers. To add a vehicle type, write a new model and plant. The QP code stays the same.
- `ClosedLoopSimulation` takes any `VehiclePlant`, `TrackingController` and ground estimator.
  `tests/test_simulation_timing.cpp` injects a counting test double to verify the schedule of the control rate.

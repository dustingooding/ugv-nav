# Source layout

[Architecture](architecture.md) shows how these parts work together.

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
  path_shift              the cheapest way beside a path, within the most offset and the turns of the vehicle
  shifted_path            the path that a vehicle drives with such a shift, and what keeps it from driving it
  shift_planner           ShiftPlanner: chooses the shift on the local map while the vehicle drives
  motion_state            driving, stopping or holding: stop requests, their rank and the transition
  speed_profile           v(s) from cruise speed, lateral accel, grade, grip, drive swing; impasse check
  recovery_governor       lower speed for a vehicle that is far off its path
  impasse_monitor         evidence that the vehicle cannot make its route
  zone_guard              the zones ahead of the vehicle, on its course and on a heading
  ground_costmap          the cost layer of the ground for one vehicle, for the maps of costmap/
  tipping                 static check that a slope does not tip the vehicle
  guidance_runner         GuidanceRunner: from the command, the estimate and the zones to the reference
  reference               heading/speed references; Course::reference_from(s) and the rejoining reference
  mpc_config              MpcWeights and MpcConfig
  horizon_reference       the reference states and feedforward inputs of the horizon, and the nominal rollout
  condensed_horizon       the predicted states as linear functions of the inputs, and their cost
  condensed_qp            the QP in the inputs and the slacks: dense Hessian, rows of shared expressions
  mpc_qp                  MpcQp: makes the condensed QP of one control cycle
  qp_solver               QpSolver: solves a condensed QP with the solver of merit
  merit_problem           MeritProblem: gives a condensed QP to merit, for its solver and its checker
  qp_check                QpChecker: gives a solution to the proven checker of merit. QpCheckTally: counts the results
  mpc_controller          MpcController<MotionModel>: linearization, SQP iterations, safe fallback
  waypoint_mission        progress along the course, laps, closest approach to each waypoint
  tracking_controller     ControlRequest/ControllerOutput and the TrackingController concept
  drive_command           DriveCommand: acceleration, steering and gear of a direct drive; TravelDirection
  travel_frame            the view of a vehicle that backs up as one that drives forward, and its way back to the body
  drive_interface         DriveInterface concept and DirectDrive: from the controller output to the drive command
  side_speed_drive        side speed setpoints of a skid-steer
  guided_drive            speed and yaw-rate setpoints of an autopilot in guided mode
  command_gate            the last check of those setpoints: it calls the proven step in Ada
  direct_gate             the last check of the acceleration and the turn in direct drive, also proven in Ada
  axle_grip, side_grip    how axles or sides share the load, the drive and the grip
  turn_response           how much of the commanded turn the vehicle makes
  ground_estimate         GroundEstimate: what the vehicle learned of the ground
  ground_recorder         the best ground reading of each stretch of the drive, for the planner's map
  imu_mount               the IMU reading at its mount as the motion of base_link
  raw_imu, tilt_filter    the IMU reading of base_link with gravity removed, with no state estimator
  wheel_speed_motion      the acceleration from the wheel speed, for the tilt filter
  latest_value_adapter    the estimate from the newest GNSS fix, with no filter
  sensor_spec             SensorSet: the sensors of a vehicle, their timing and their errors
  frame_transform, ground_in_frame   where one frame lies in another, and a ground source seen from another frame
  pose_smoother           spreads a correction of the position over time
  estimate_switch         takes the autopilot's estimate when the vehicle's own filter fails: it calls the proven step
  estimate_monitor        whether a cycle can drive on its estimate, and when the position is lost: proven steps
  emergency_stop          the gear and the latch of the emergency stop: proven steps
  state_estimate          StateEstimate: the state with its covariance, status and age, and the ground slope
  local_ground            the estimated slope and its trend for the prediction models, and no map
  control_cycle_input     ControlCycleInput: the estimate and the sensor readings of one cycle
  gnss_reading, side_drive_command   a GNSS fix, and the command of a side drive
  reading_history         the recent readings of a sensor, to compare readings of one time
  control_runtime         ControlRuntime: one cycle of guidance, ground estimator, controller and drive
src/costmap/              library costmap::costmap (namespace costmap): the traversability map, with no vehicle physics
  grid, tile_grid         the geometry of the cells, and a grid that holds only the tiles in use
  estimate, ground_map    ground properties from several sources, fused by confidence
  costmap, footprint      cost layers, inflation, and the cost under the vehicle outline
  zones, polygon          keep-out and keep-in zones
  search                  hybrid A* route search
  learned_ground          what the vehicle measured of the ground, as a source of the ground map
src/mavlink/              library mavlink_link::link (namespace mavlink_link): the MAVLink messages of guided mode
  codec                   encoder, parser and decoders: guided setpoint, HEARTBEAT, ATTITUDE, SCALED_IMU,
                          LOCAL_POSITION_NED, WHEEL_DISTANCE, SERVO_OUTPUT_RAW, EKF_STATUS_REPORT, GPS_RAW_INT, TIMESYNC;
                          NED/FRD to ENU/FLU
  autopilot_clock         the offset of the clock of the autopilot, from TIMESYNC round trips
  autopilot_estimate      the autopilot's solution as a StateEstimate, with its covariance and statuses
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
src/planning/             library planning::planning (namespace planning): route planning, with no simulation
  control_side            ControlSide concept: what the route supervisor needs of a vehicle
  route_supervisor        RouteSupervisor: the control side of route planning
  route_gate              RouteGate: holds a route until the operator approves it; the route preview
  route_planner           RoutePlanner: judges and searches routes on the planner map
  route_shaping           searches a way around the impasses of a route
  planner_world           PlannerWorld: the ground, the zones, the vehicle and the settings that the map comes from
  planner_map, map_area   PlannerMap: the traversability map of one vehicle, and its area
  planner_thread          PlannerThread: a RoutePlanner in its own thread
  supervisor              Supervisor: route supervisor and planner in one thread, for headless runs
src/simulation/           library sim::simulation (namespace sim): the simulated vehicles and the closed-loop harness
  tire                    brush-model tire force: slip curve, sliding force, wheel spin and lockup
  surface_contact         frame of the ground under the vehicle: normal, forward and left directions
  wheeled_body            3D rigid body on wheels or side patches: grip as a lateral constraint, slides, yaw dynamics
  travel_limits           the gear of a simulated vehicle, its top speed, and when it changes the gear
  vehicle_plant           VehiclePlant concept for the "true" simulated vehicles
  ackermann_plant         steering and drive lags, limits, power, brake balance, two-axle rigid body, brake hold
  skid_steer_plant        side mixer: per-side lag and saturation, track width multiplier, surface contact
  autopilot_plant         an Ackermann vehicle behind an ArduRover autopilot in guided mode: speed and yaw-rate loops
  autopilot_filter_health  what the simulated autopilot says of its receiver and its filter, with GNSS outages
  autopilot_telemetry     the autopilot side: streams the telemetry messages at their rates
  mavlink_guided_link     the MAVLink link between the controller and the autopilot, with its CPU time
  sensor_errors           the errors and the timing of a sensor channel
  autopilot_filter        stands in for the autopilot's filter as the backup in a direct drive
  gnss_receiver           GNSS fixes of the antenna, with scripted faults
  imu_unit                raw IMU readings at the mount
  scalar_sensor           compass, motor-speed wheel speed and steering sensor
  body_attitude           pitch and roll of the body on its suspension
  body_motion             the true motion of the body, which the sensors read
  closed_loop_simulation  ClosedLoopSimulation<Plant, Controller, Ground, Drive, Link>: ZOH control, plant at
                          physics rate; a direct link or MAVLink
  ground_truth_slope      the truth provider's slope and slope trend under the vehicle, for the state estimate
src/mujoco_simulation/    library sim::mujoco (namespace sim): bodies on the MuJoCo physics engine
  mujoco_world            MujocoWorld: a compiled model and its state; a warning of MuJoCo is an error
  elastic_tire            ElasticTire: the traction curve with a deflection, so the tire also holds at rest
  mujoco_tire             MujocoTire: an ElasticTire and a spring against the load, on a wheel that touches the terrain
  ground_window           GroundWindow: the samples of the terrain about the vehicle, for the body to touch
  mujoco_ackermann_plant  MujocoAckermannPlant: an Ackermann vehicle as a body on four sprung wheels, or with a solid rear axle
src/assured/              library assured::assured (namespace assured): the proven parts in Ada/SPARK, behind a C interface
  assured-bounded_value, assured-clock, assured-flags   numbers, times and flags from their raw bits
  assured-magnitudes      the numbers that the gates calculate with, and how they limit them
  assured-command_gate    the limits and the stop of the setpoints for the autopilot
  assured-direct_gate     the limits and the stop of the commands for the actuators
  assured-estimates       when an estimate is usable, and when it is a new one
  assured-estimate_switch, assured-estimate_monitor, assured-emergency_stop   the safety decisions
  include/assured/        the C++ headers that wrap the C interface
src/config/               library config::config (namespace config): strict JSON documents for the control-side parameters
  document, fields        reads and merges documents; maps the fields of a structure to JSON
  control_fields, sensor_fields   the JSON fields of the control parameters and the sensor sets
src/app/                  library app::support and the vehicle_sim executable (namespace app)
  app_settings            AppSettings, the three vehicle types and make_simulation (AnySimulation)
  configuration           loads config/ and writes the settings back
  simulation_fields       the JSON fields of the simulation settings
  knobs                   the live tuning knobs of each vehicle
  scenarios, terrains, surfaces, sensor_sets, zone_sets   the preset types and their lookup
  waypoint_input, zone_input, elevation_input             input from JSON, in map or wgs84
  planner_world           the PlannerWorld and the local costmap of the active vehicle, from the settings
  operator_mission        scripted missions
  teleport, sensor_switches   actions of the UI on a running simulation
  telemetry               JSON for the UI
  simulation_server       HTTP and SSE server with the simulation thread (vehicle_sim only)
  headless_runner         one headless run: its report and its result
  batch_runner            many headless runs in parallel, from JSON to JSON lines
  main                    the command line (vehicle_sim only)
config/                   the configuration files (see docs/configuration.md)
examples/                 waypoint files in the map and wgs84 frames
web/                      dashboard (plain HTML/CSS/JS, no build step), served by the executable
tests/                    Catch2 unit tests and closed-loop acceptance tests for all vehicles
```

Each library keeps its headers in `include/<namespace>/`, apart from its sources: for example
`src/simulation/include/sim/ackermann_plant.hpp`, included as `"sim/ackermann_plant.hpp"`. Guidance and control run on
the vehicle, so the control library does not see the simulation headers. The `guidance_tests` executable links only
the control library, and `planning_tests` links only the planning library. Tests check that the control, estimation,
configuration and planning libraries define no simulation symbol.

Concepts compose all the parts:

- `MotionModel` is the prediction model of the controller. It supplies the derivative and Jacobians, the turn limits,
  the coupled linear limits, the curvature feedforward and the fallback turn command.
- `MpcController<Model>` has one definition. The library instantiates it explicitly for `AckermannModel` and
  `SkidSteerModel` and their wrappers. To add a vehicle type, write a new model and plant. The QP code stays the same.
- `ClosedLoopSimulation` takes any `VehiclePlant`, `TrackingController`, ground estimator and `DriveInterface`.
  `tests/test_simulation_timing.cpp` injects a counting test double to verify the schedule of the control rate.

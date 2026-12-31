# Architecture

This page shows the structure of ugv-nav in the four levels of the [C4 model](https://c4model.com/). They are the
system context, the containers, the components and the code. Three more views show the order of events, the libraries, and
the deployment. [DESIGN.md](../DESIGN.md) gives the algorithms and the reasons for the decisions.

| View | Question that it answers |
|---|---|
| [1. System context](#1-system-context) | Who uses ugv-nav, and what is outside it? |
| [2. Containers](#2-containers) | What runs, and how do the parts talk? |
| [3. Components](#3-components) | What is in the process, and in which thread? |
| [4. Code](#4-code-the-concepts) | Which concepts connect the types? |
| [5. Dynamic views](#5-dynamic-views) | What occurs in one control cycle, to one route, after a block, and at a stop? |
| [6. Libraries](#6-libraries) | Which library depends on which? |
| [7. Deployment](#7-deployment) | What runs on a vehicle? |

All diagrams use the same colors. An arrow points from the part that starts the interaction, or in the direction of the
data that its label names.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart LR
  person(["Person"]):::person
  vehicle["On-vehicle role<br/>a vehicle needs this part"]:::vehicle
  both["Both<br/>on-vehicle roles and simulation"]:::mixed
  host["Host only<br/>UI, files, reports"]:::host
  sim["Simulation only<br/>takes the place of the vehicle"]:::sim
  ext["Outside the system"]:::ext
  person ~~~ vehicle ~~~ sim ~~~ both ~~~ host ~~~ ext
  classDef person fill:#08427b,stroke:#052e56,color:#ffffff
  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef mixed fill:#1168bd,stroke:#a8560f,stroke-width:5px,color:#ffffff
  classDef host fill:#4b5f73,stroke:#334252,color:#ffffff
  classDef sim fill:#a8560f,stroke:#743b0a,color:#ffffff
  classDef ext fill:#8a8a8a,stroke:#5f5f5f,color:#ffffff
```

## 1. System context

ugv-nav plans routes for a ground vehicle and controls it along them. The vehicle is simulated, and the simulation is a
part of the system. No real vehicle or autopilot connects to it.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  operator(["<b>Operator</b><br/>[Person]<br/>sends routes and zones, approves routes,<br/>selects Park or Drive, stops the vehicle"]):::person
  developer(["<b>Developer or CI</b><br/>[Person]<br/>runs scenarios, missions and sweeps"]):::person
  system["<b>ugv-nav</b><br/>[Software system]<br/>plans routes on a traversability map, tracks them<br/>with MPC, and simulates the vehicle"]:::mixed
  osm["<b>OpenStreetMap tile server</b><br/>[External system]<br/>base map images"]:::ext
  dem["<b>AWS terrain tiles</b><br/>[External system]<br/>elevation images"]:::ext

  operator -->|"drives and tunes the vehicle<br/>[browser]"| system
  developer -->|"runs vehicle_sim --headless,<br/>reads the report and the CSV<br/>[command line]"| system
  system -->|"loads the base map<br/>[HTTPS]"| osm
  system -->|"loads real elevation<br/>[HTTPS]"| dem

  classDef person fill:#08427b,stroke:#052e56,color:#ffffff
  classDef mixed fill:#1168bd,stroke:#a8560f,stroke-width:5px,color:#ffffff
  classDef ext fill:#8a8a8a,stroke:#5f5f5f,color:#ffffff
```

The browser loads both kinds of tiles. `vehicle_sim` makes no requests to other systems.

## 2. Containers

A container is a part that runs or that holds data. There is one process, `vehicle_sim`, with two modes.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  operator(["<b>Operator</b><br/>[Person]"]):::person
  developer(["<b>Developer or CI</b><br/>[Person]"]):::person
  tiles["<b>Map and elevation tile servers</b><br/>[External systems]"]:::ext

  subgraph system["ugv-nav [Software system]"]
    web["<b>Dashboard</b><br/>[Container: HTML, CSS and JavaScript in the browser]<br/>world view, charts, approval panel, zone editor, knobs"]:::host
    server["<b>vehicle_sim, visualizer mode</b><br/>[Container: C++23 process]<br/>HTTP server, control side, planner, simulated vehicle<br/>in real time"]:::mixed
    headless["<b>vehicle_sim --headless</b><br/>[Container: the same executable]<br/>the same control side, planner and simulated vehicle<br/>as fast as it can, in one thread"]:::mixed
    config[("<b>config/</b><br/>[Container: JSON files]<br/>vehicles, terrains, surfaces, scenarios,<br/>sensor sets, zone sets, settings")]:::host
  end

  operator -->|"uses"| web
  developer -->|"starts with flags<br/>and mission files"| headless
  web -->|"commands and queries<br/>[JSON over HTTP, /api/*]"| server
  server -->|"telemetry frames, 30 Hz<br/>[server-sent events, /api/stream]"| web
  web -->|"loads tiles<br/>[HTTPS]"| tiles
  server -->|"reads at start-up"| config
  headless -->|"reads at start-up"| config

  classDef person fill:#08427b,stroke:#052e56,color:#ffffff
  classDef mixed fill:#1168bd,stroke:#a8560f,stroke-width:5px,color:#ffffff
  classDef host fill:#4b5f73,stroke:#334252,color:#ffffff
  classDef ext fill:#8a8a8a,stroke:#5f5f5f,color:#ffffff
```

`vehicle_sim` also serves the files of the dashboard from `web/`. The browser sends the elevation to `vehicle_sim` as a
height grid (`POST /api/elevation` or `/api/teleport`).

## 3. Components

### 3a. The visualizer process and its threads

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  web["<b>Dashboard</b><br/>[Container]"]:::host

  subgraph process["vehicle_sim, visualizer mode [Container]"]
    subgraph http["HTTP threads"]
      api["<b>HTTP endpoints</b><br/>[SimulationServer, cpp-httplib]<br/>checks requests, sends frames"]:::host
    end
    subgraph loop["Simulation thread"]
      side["<b>Control side</b><br/>[RouteSupervisor, StateEstimator, ControlRuntime]<br/>estimates, tracks the route, stops the vehicle"]:::vehicle
      plant["<b>Simulated vehicle</b><br/>[plant, sensors, delays, link]"]:::sim
    end
    subgraph planning["Planner thread"]
      planner["<b>Planner</b><br/>[PlannerThread, RoutePlanner]<br/>judges and searches routes"]:::vehicle
      map[("<b>Planner map</b><br/>[PlannerMap]<br/>ground, zones,<br/>learned and sensed ground")]:::vehicle
    end
  end

  web <-->|"JSON over HTTP,<br/>telemetry frames [SSE]"| api
  api <-->|"commands,<br/>state"| side
  side <-->|"drive command,<br/>sensor readings"| plant
  side -->|"PlanRequest, VerdictRequest,<br/>ground readings, position"| planner
  planner -->|"PlanResult, RouteVerdict"| side
  planner --> map

  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef host fill:#4b5f73,stroke:#334252,color:#ffffff
  classDef sim fill:#a8560f,stroke:#743b0a,color:#ffffff
```

- **Simulation thread.** It steps the simulation in real time, exchanges messages with the planner and makes the frames.
  The control side and the simulated vehicle share this thread.
- **Planner thread.** It exchanges messages with the control side and never holds up a control cycle with its work. A
  newer route request replaces the one that it works on.
- **HTTP threads.** A mutex guards the simulation state between them and the simulation thread. The endpoint for the
  costmap reads the planner map directly, under the lock of the planner.
- **Settings.** A change of the vehicle, the terrain, the surface, the elevation, the zones or the knobs goes to the
  simulation and to the planner. Each planner map comes from the same settings.

This diagram shows the inside of the control side, and which command goes to which part:

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  routecmd["<b>Operator: routes</b><br/>routes, approval"]:::data
  drivecmd["<b>Operator: vehicle</b><br/>gear, emergency stop, zones,<br/>heading, preset course"]:::data
  planner["<b>Planner</b>"]:::vehicle

  subgraph side["Control side"]
    routes["<b>Route supervisor</b><br/>[RouteSupervisor, RouteGate]<br/>asks for routes and verdicts,<br/>holds a route until approval"]:::vehicle
    runtime["<b>Control runtime</b><br/>[ControlRuntime]<br/>guidance, ground estimator,<br/>MPC and drive interface"]:::vehicle
    sensing["<b>State estimation</b><br/>[StateEstimator, or another source: see 3d]<br/>pose, speed, slope and their covariance"]:::vehicle
  end
  plant["<b>Simulated vehicle</b><br/>[plant and sensors]"]:::sim

  routecmd --> routes
  drivecmd --> runtime
  routes <-->|"plan and verdict<br/>messages"| planner
  routes -->|"released route,<br/>waiting place"| runtime
  runtime -->|"status,<br/>impasse reports"| routes
  runtime -->|"ground readings and position,<br/>once a second"| planner
  sensing -->|"StateEstimate,<br/>IMU reading"| runtime
  runtime -->|"drive command"| plant
  plant -->|"turn, wheel speed,<br/>drive"| runtime
  plant -->|"IMU, GNSS, compass,<br/>wheel speed"| sensing

  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef sim fill:#a8560f,stroke:#743b0a,color:#ffffff
  classDef data fill:#ffffff,stroke:#1168bd,color:#1a1a1a
```

- **Object ownership.** `SimulationServer` owns the `RouteSupervisor`, the `PlannerThread` and the simulation.
  `ClosedLoopSimulation` owns the `ControlRuntime` and the `StateEstimator`, because it takes the place of the program
  that would run them on a vehicle. The diagrams show the roles, not the ownership.
- **Commands that do not go through the planner.** A preset course and a heading command go to the guidance at once, by
  design, with no preview and no approval. All other routes go through the planner
  and the gate.
- [§3e](#3e-the-headless-mode) shows the same parts in the headless mode.

### 3b. The control runtime

`ControlRuntime` is the control side of one vehicle. It has no input or output of its own, no clock and no thread. The
caller runs `cycle(ControlCycleInput)` at the control rate and sends the command that it returns.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  input["<b>ControlCycleInput</b><br/>StateEstimate, IMU, turn, wheel speed, drive"]:::data
  route["<b>Command</b><br/>route or heading, gear,<br/>emergency stop, zones"]:::data

  subgraph runtime["ControlRuntime [Component]"]
    slope["<b>Local ground</b><br/>[local_ground]<br/>plane of the estimated slope<br/>and its easing trend"]:::vehicle
    ground["<b>Ground estimator</b><br/>[GroundEstimator]<br/>learns grip, load and turn response"]:::vehicle
    recorder["<b>Ground recorder</b><br/>[GroundRecorder]<br/>best reading of each stretch"]:::vehicle
    smoother["<b>Pose smoother</b><br/>[PoseSmoother]<br/>spreads a position correction over time"]:::vehicle
    guidance["<b>Guidance</b><br/>[GuidanceRunner]<br/>course, speed profile, progress, stops,<br/>zones, local costmap, impasse evidence"]:::vehicle
    mpc["<b>Controller</b><br/>[MpcController, MpcQp, QpSolver with DAQP]<br/>tracks the reference over the horizon"]:::vehicle
    drive["<b>Drive interface</b><br/>[DirectDrive, SideSpeedDrive or GuidedDrive]<br/>makes the command of the drive"]:::vehicle
  end

  command["<b>Drive command</b><br/>drive and steering, side speeds,<br/>or autopilot setpoints"]:::data
  readings["<b>Ground readings</b><br/>for the planner map"]:::data

  route --> guidance
  input -->|"slope and trend"| slope
  input -->|"readings"| ground
  input -->|"estimate"| smoother
  input -->|"estimate, IMU"| guidance
  slope -->|"prediction ground"| ground
  slope -->|"prediction ground"| mpc
  ground -->|"grip and resistance<br/>of this cycle"| recorder
  recorder --> readings
  ground -->|"GroundEstimate"| guidance
  ground -->|"GroundEstimate"| mpc
  smoother -->|"smooth offset"| guidance
  smoother -->|"smooth position"| mpc
  guidance -->|"ReferenceTrajectory"| mpc
  mpc -.->|"was the solve usable?"| guidance
  mpc -->|"ControllerOutput"| drive
  drive --> command

  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef data fill:#ffffff,stroke:#1168bd,color:#1a1a1a
```

### 3c. Who knows the ground

| Part | What it knows of the ground |
|---|---|
| Planner (`RoutePlanner`) | The planner map: terrain and surface with a confidence, the zones, what the vehicle learned and sensed |
| Guidance (`GuidanceRunner`) | The course, the zones, a local costmap around the vehicle, and the terrain and surface under the course for its speed profile (`SpeedProfileParams::ground`) |
| Ground estimator and controller | No map: only the slope and its trend from the estimate, and the grip, load and turn response that the vehicle learned |
| Simulated vehicle | The true terrain and surface |

The application fills the speed profile and the local costmap of the guidance from the same presets as the planner map.
No sensor supplies them. On a vehicle, they are expected to come from map tiles (GIS or similar) together with local data
from its sensors. That source is not designed yet.

### 3d. State estimation: four sources of the estimate

The drive and the sensor set select one source. Each source fills the same `ControlCycleInput`, so the control runtime
does not know which one it has.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart LR
  subgraph simulated["Simulated vehicle and sensors [sim]"]
    truth["<b>Truth</b><br/>plant state with noise,<br/>true slope"]:::sim
    units["<b>Sensor units</b><br/>[ImuUnit, GnssReceiver, ScalarSensor]<br/>errors, rate, latency, clock"]:::sim
    autopilot["<b>Autopilot plant</b><br/>[AutopilotPlant, AutopilotTelemetry]<br/>simulated ArduRover"]:::sim
  end

  estimator["<b>State estimator</b><br/>[estimation::StateEstimator]<br/>error-state Kalman filter with replay"]:::vehicle
  adapters["<b>Adapters with no filter</b><br/>[control::LatestValueAdapter,<br/>control::RawImuAdapter]"]:::vehicle
  receiver["<b>Telemetry receiver</b><br/>[mavlink_link::TelemetryReceiver]"]:::vehicle
  input["<b>ControlCycleInput</b>"]:::data

  truth -->|"set perfect"| input
  units -->|"IMU, GNSS and compass:<br/>all other presets"| estimator
  units -->|"a set without one of the three"| adapters
  autopilot -->|"guided drive<br/>[MAVLink frames in memory]"| receiver
  estimator --> input
  adapters --> input
  receiver --> input

  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef sim fill:#a8560f,stroke:#743b0a,color:#ffffff
  classDef data fill:#ffffff,stroke:#1168bd,color:#1a1a1a
```

In direct drive, the command of an Ackermann vehicle goes to the actuators through the direct gate (`control::DirectGate`).
In guided drive, the setpoint goes through the command gate (`control::CommandGate`) and back to the autopilot plant as a
MAVLink frame (`MavlinkGuidedLink`).

### 3e. The headless mode

`vehicle_sim --headless` has one thread. (`--batch` does several such runs side by side, each with its own simulation, planner and
settings.) The planner answers each request at once, so a run gives the same result each
time. `Supervisor` joins the `RouteSupervisor` and the `RoutePlanner` for this. The flags select one of two kinds of run:

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  flags["<b>Command line</b><br/>[main]<br/>flags and configuration"]:::host
  scenario["<b>Scenario, waypoint or heading run</b><br/>[headless_runner]<br/>gives its course or heading at the start"]:::host
  steps["<b>Mission run (--mission)</b><br/>[OperatorMissionRunner]<br/>does the steps of the operator, in order"]:::host
  supervisor["<b>Supervisor</b><br/>[RouteSupervisor with RoutePlanner]<br/>mission run: routes, approval, verdicts<br/>other runs: only verdicts"]:::vehicle
  simulation["<b>Closed loop</b><br/>[ClosedLoopSimulation]<br/>control side and simulated vehicle"]:::mixed
  report["<b>Results</b><br/>report, CSV, summary row,<br/>exit code"]:::host

  flags --> scenario
  flags --> steps
  steps -->|"routes,<br/>approval"| supervisor
  steps -->|"gear, emergency stop,<br/>zones, GNSS faults"| simulation
  scenario -->|"course or<br/>heading"| simulation
  supervisor -->|"released routes"| simulation
  simulation -->|"status,<br/>impasse reports"| supervisor
  simulation --> report
  supervisor -->|"verdicts"| report

  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef mixed fill:#1168bd,stroke:#a8560f,stroke-width:5px,color:#ffffff
  classDef host fill:#4b5f73,stroke:#334252,color:#ffffff
```

A scenario run judges its course on the planner map at the start, and it does not plan again after a block. The vehicle
stops short of the block and holds there until the end of the run. The mission runner calls the `Supervisor` before
each step of the simulation.

## 4. Code: the concepts

C++ concepts connect the parts at compile time, with no virtual functions.

```mermaid
classDiagram
  direction LR
  class MotionModel {
    <<concept>>
    derivative()
    jacobians()
    turn_limits()
  }
  class TrackingController {
    <<concept>>
    compute(ControlRequest) ControllerOutput
  }
  class LearnsGround {
    <<concept>>
    update(ControlCycleInput, ControlInput)
    estimate() GroundEstimate
  }
  class DriveInterface {
    <<concept>>
    command(DriveRequest) Command
  }
  class VehiclePlant {
    <<concept>>
    step(Command, dt)
    state() VehicleState
  }
  class ControlSide {
    <<concept>>
    guidance() GuidanceRunner
    measured_state() VehicleState
    follow_course(Course)
  }
  class ControlRuntime {
    cycle(ControlCycleInput) Command
  }
  class ClosedLoopSimulation {
    step()
  }

  MotionModel <|.. AckermannModel
  MotionModel <|.. SkidSteerModel
  MotionModel <|.. TerrainAwareModel
  TrackingController <|.. MpcController
  LearnsGround <|.. GroundEstimator
  LearnsGround <|.. NoGroundEstimator
  DriveInterface <|.. DirectDrive
  DriveInterface <|.. SideSpeedDrive
  DriveInterface <|.. GuidedDrive
  VehiclePlant <|.. AckermannPlant
  VehiclePlant <|.. SkidSteerPlant
  VehiclePlant <|.. AutopilotPlant
  VehiclePlant <|.. MujocoAckermannPlant

  ControlSide <|.. ControlRuntime
  ControlSide <|.. ClosedLoopSimulation

  RouteSupervisor ..> ControlSide : gives routes to
  TerrainAwareModel ..> MotionModel : wraps one
  MpcController ..> MotionModel : predicts with
  GroundEstimator ..> MotionModel : predicts with
  ControlRuntime *-- TrackingController
  ControlRuntime *-- LearnsGround
  ControlRuntime *-- DriveInterface
  ClosedLoopSimulation *-- ControlRuntime
  ClosedLoopSimulation *-- VehiclePlant
  AutopilotPlant *-- AckermannPlant : drives
  AutopilotPlant *-- MujocoAckermannPlant : or drives
```

The application has five vehicle types (`app_settings.hpp`). `AnySimulation` is a `std::variant` of their simulations.

| Vehicle type | Model | Drive interface | Plant | Link |
|---|---|---|---|---|
| `AckermannVehicle` | `TerrainAwareModel<AckermannModel>` | `DirectDrive` | `AckermannPlant` | `DirectLink` |
| `GuidedAckermannVehicle` | `TerrainAwareModel<AckermannModel>` | `GuidedDrive` | `AutopilotPlant` | `MavlinkGuidedLink` |
| `MujocoAckermannVehicle` | `TerrainAwareModel<AckermannModel>` | `DirectDrive` | `MujocoAckermannPlant` | `DirectLink` |
| `GuidedMujocoAckermannVehicle` | `TerrainAwareModel<AckermannModel>` | `GuidedDrive` | `AutopilotPlant<MujocoAckermannPlant>` | `MavlinkGuidedLink` |
| `SkidSteerVehicle` | `TerrainAwareModel<SkidSteerModel>` | `SideSpeedDrive` | `SkidSteerPlant` | `DirectLink` |

## 5. Dynamic views

### 5a. One control cycle

This is a cycle with a usable estimate. [DESIGN.md](../DESIGN.md) §4 describes the cycles without one.

```mermaid
sequenceDiagram
  participant S as Caller<br/>(ClosedLoopSimulation)
  participant R as ControlRuntime
  participant E as GroundEstimator
  participant G as GuidanceRunner
  participant C as MpcController
  participant D as DriveInterface

  S->>S: read the sensors and the estimate
  S->>R: cycle(ControlCycleInput)
  R->>E: set the local ground
  R->>C: set the local ground
  R->>E: update(input, last command)
  E-->>R: GroundEstimate
  R->>R: record the ground, smooth the position
  R->>G: update(estimate, IMU, ground, offset)
  G-->>R: ReferenceTrajectory
  R->>C: compute(ControlRequest)
  C-->>R: ControllerOutput
  R->>G: report_solve(usable)
  R->>D: command(DriveRequest)
  D-->>R: drive command
  R-->>S: drive command
  S->>S: apply it after the actuation delay, step the plant
```

### 5b. One route, from the operator to the vehicle

```mermaid
sequenceDiagram
  actor O as Operator
  participant W as Dashboard
  participant S as SimulationServer
  participant R as RouteSupervisor
  participant P as PlannerThread
  participant C as ControlRuntime

  O->>W: draw a route
  W->>S: POST /api/waypoints
  S->>R: request(route)
  R-->>S: PlanRequest
  S->>P: submit(PlanRequest)
  S-->>W: planning
  Note over C: the vehicle drives, stops or holds as before
  P->>P: widen the map, judge the route, search around an impasse,<br/>build the course for the vehicle
  S->>P: take()
  P-->>S: PlanResult with a RoutePreview
  S->>R: take(PlanResult)
  alt auto-approve
    R->>C: follow_course or append_course
  else approval required
    R->>R: hold the route in RouteGate
    S-->>W: frame with pending
    W->>S: GET /api/pending
    S-->>W: preview
    O->>W: approve
    W->>S: POST /api/approve
    S->>R: approve()
    R->>C: follow_course or append_course
  end
```

The course of a long route takes seconds to build. The planner builds it, and the control side only swaps it in. While the
vehicle waits for the planner or for the approval, it can drive on. So the course of an append keeps the curve of the old
legs. When the vehicle is not on that course, the guidance builds the course again from where the vehicle is.

### 5c. A new route after a block

The guidance checks its course on its local costmap. When it finds lethal ground there, the vehicle is still driving.

```mermaid
sequenceDiagram
  participant C as Guidance
  participant R as RouteSupervisor
  participant P as Planner
  participant G as RouteGate

  C->>C: find lethal ground on the course
  C-->>R: status: blocked
  R->>C: waiting_place()
  C-->>R: a place on the course<br/>where the vehicle can stop
  R->>P: PlanRequest: rest of the route<br/>from that place, sensed lethal cells
  R->>C: wait_at(place)
  Note over C: the vehicle drives on,<br/>and stops at the place<br/>if no route comes in time
  P->>P: add the sensed cells to the map,<br/>judge, search a way around
  P-->>R: PlanResult with a RoutePreview
  R->>G: submit
  opt approval required
    Note over G: the route waits<br/>for the operator
  end
  G-->>R: released route
  Note over R: keeps the route until<br/>the vehicle is at the place
  R->>C: follow_course
  C-->>R: status: new route
```

- **Hold in place of a block.** When the vehicle holds at an impasse, or a zone blocks the course, the request has no
  sensed cells. The planner knows the zones.
- **Zone breach.** A vehicle that stands in a breach gets a way out of the zone. It starts where the vehicle is.
- **Dropped answers.** The supervisor drops the way around when the vehicle drives another route, or when something moves
  the vehicle more than 3 m off the place. It then asks again from where the vehicle is.

### 5d. Driving, stopping and holding

The guidance has one motion state (`MotionState`). Each cycle collects the stop requests, and `resolve_stops` selects
one of them.

```mermaid
stateDiagram-v2
  [*] --> Driving
  Holding --> Driving: no stop request
  Driving --> Stopping: stop request
  Stopping --> Driving: no stop request
  Stopping --> Holding: at rest, for a planned stop also at its place
  Driving --> Holding: arrival, or no command
  Holding --> Stopping: vehicle moves at a block, or a planned stop moves on
```

The hardest braking wins. Of stops that brake equally hard, the first cause in this table wins:

| Cause (`StopCause`) | When | Braking |
|---|---|---|
| `emergency` | The emergency stop is latched | urgent |
| `zone_breach` | The vehicle is in a zone that its command does not drive it out of | urgent |
| `near_block` | A zone or lethal ground is nearer than the planned braking | urgent |
| `park` | The gear is Park | comfortable |
| `position_lost` | The vehicle does not know well enough where it is | comfortable |
| `planned_stop` | The plan stops short of a block, or at the place where the vehicle waits for a new route | comfortable |
| `arrival` | The vehicle is at the end of its open route | comfortable |
| `no_command` | There is no route and no heading | comfortable |

- An urgent stop uses all of the learned grip. A comfortable stop keeps to the comfort deceleration.
- While the vehicle stops for `park` or `position_lost`, the guidance still looks ahead. A block on the way can make the
  stop urgent.
- In a hold for one of the causes `emergency`, `zone_breach`, `park` and `position_lost`, the vehicle keeps holding also
  when it slides. A hold keeps the heading at which it started.

## 6. Libraries

An arrow means "links to", as the `CMakeLists.txt` files state it. The arrows leave out a link that another one implies.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  exe["<b>vehicle_sim</b><br/>[executable, src/app]<br/>main, SimulationServer, headless runner"]:::host
  app["<b>app::support</b><br/>[library, src/app]<br/>settings, knobs, telemetry,<br/>missions, presets"]:::host
  sim["<b>sim::simulation</b><br/>[library, src/simulation]<br/>plants, sensors, closed loop"]:::sim
  mujoco["<b>sim::mujoco</b><br/>[library, src/mujoco_simulation]<br/>the F-150 and the X-Maxx<br/>on sprung wheels"]:::sim
  planning["<b>planning::planning</b><br/>[library, src/planning]<br/>route supervisor, approval gate,<br/>planner and its map"]:::vehicle
  config["<b>config::config</b><br/>[library, src/config]<br/>strict JSON documents"]:::vehicle
  estimation["<b>estimation::estimation</b><br/>[library, src/estimation]<br/>navigation filter, slope"]:::vehicle
  mavlink["<b>mavlink_link::link</b><br/>[library, src/mavlink]<br/>guided-mode messages"]:::vehicle
  control["<b>control::control</b><br/>[library, src/control]<br/>guidance, MPC, ground estimator, runtime"]:::vehicle
  assured["<b>assured::assured</b><br/>[library in Ada/SPARK, src/assured]<br/>command gates, safety decisions, proven"]:::vehicle
  costmap["<b>costmap::costmap</b><br/>[library, src/costmap]<br/>ground map, costmap, zones, search"]:::vehicle

  httplib["cpp-httplib"]:::ext
  json["nlohmann/json"]:::ext
  mavheaders["MAVLink headers"]:::ext
  daqp["DAQP (solver core)"]:::ext
  merit["merit (proven QP checker)"]:::ext
  eigen["Eigen"]:::ext
  mujocolib["MuJoCo"]:::ext

  exe --> app
  exe --> httplib
  app --> mujoco
  mujoco --> sim
  mujoco --> mujocolib
  app --> config
  app --> planning
  planning --> control
  sim --> estimation
  sim --> mavlink
  config --> control
  config --> json
  estimation --> control
  mavlink --> control
  mavlink --> mavheaders
  control --> costmap
  control --> assured
  control --> daqp
  control --> merit
  control --> eigen

  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef host fill:#4b5f73,stroke:#334252,color:#ffffff
  classDef sim fill:#a8560f,stroke:#743b0a,color:#ffffff
  classDef ext fill:#8a8a8a,stroke:#5f5f5f,color:#ffffff
```

- The seven libraries in blue do not link to the simulation. CTest cases check that `control`, `estimation`, `config` and
  `planning` define no simulation symbols and use none of MuJoCo.
- **`planning` takes any vehicle and any site.** `RouteSupervisor` works with a type that satisfies the `ControlSide`
  concept, as `ControlRuntime` does. `PlannerMap::build` takes a `PlannerWorld`: ground sources, zones and the vehicle.
- [Source layout](source-layout.md) lists the files of each library.

## 7. Deployment

### 7a. Today

All parts run on one development computer.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart LR
  subgraph host["Development computer or CI runner [Linux]"]
    subgraph browser["Browser"]
      web["<b>Dashboard</b>"]:::host
    end
    subgraph process["Process: vehicle_sim"]
      sim["<b>Control side, planner<br/>and simulated vehicle</b>"]:::mixed
    end
  end
  web <-->|"HTTP and SSE<br/>127.0.0.1:8080 by default"| sim

  classDef mixed fill:#1168bd,stroke:#a8560f,stroke-width:5px,color:#ffffff
  classDef host fill:#4b5f73,stroke:#334252,color:#ffffff
```

### 7b. Target

This is a plan. The repo has no vehicle program, no sensor drivers and no CAN interface. [DESIGN.md](../DESIGN.md) §18
gives the steps to it.

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 420}}}%%
flowchart TB
  subgraph vehicle["Vehicle"]
    subgraph soc["Embedded SoC"]
      subgraph app["Application core [Linux]"]
        planner["<b>Planner and its map</b>"]:::vehicle
      end
      subgraph rt["Real-time core"]
        routes["<b>Route supervisor</b>"]:::vehicle
        estimator["<b>State estimator</b>"]:::vehicle
        runtime["<b>Control runtime</b>"]:::vehicle
      end
      subgraph fpga["FPGA fabric"]
        io["<b>Sensor and CAN I/O</b><br/>hard actuator limits, watchdog"]:::planned
      end
    end
    sensors["<b>Sensors</b><br/>IMU, GNSS, compass, wheel speed,<br/>steering, drive"]:::ext
    actuators["<b>Motor and steering controllers</b>"]:::ext
  end

  routes <-->|"plan and verdict messages"| planner
  runtime -->|"ground readings"| planner
  routes -->|"released route"| runtime
  sensors --> io
  io -->|"readings"| estimator
  io -->|"turn, wheel speed, drive"| runtime
  estimator -->|"StateEstimate, IMU reading"| runtime
  runtime -->|"drive command"| io
  io -->|"CAN frames"| actuators

  classDef vehicle fill:#1168bd,stroke:#0b4884,color:#ffffff
  classDef planned fill:#ffffff,stroke:#1168bd,stroke-dasharray:5 5,color:#1a1a1a
  classDef ext fill:#8a8a8a,stroke:#5f5f5f,color:#ffffff
```

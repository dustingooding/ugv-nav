# Visualizer

- **Operator controls** (top bar). Buttons are actions and say what they do; badges are states and say what is so.
  - *E-STOP* (red, `Esc`) and *Release E-STOP* (shown only while the stop is latched).
  - *Park* (`P`) and *Drive* (`G`). *Drive* is disabled while the emergency stop is latched.
  - The *vehicle* state badge: *e-stopped*, *stopping*, *parked*, *driving*, *filter failed* (drives on slower), *holding*, *position lost*, *rolled over* or *arrived*,
    with the route number.
- **Vehicle selector** (top bar): changes the vehicle in place. The current pose and guidance stay (heading command or
  waypoint course), and each vehicle keeps its own tuning. The X-Maxx has four entries: *Direct*, and *Guided* behind an
  ArduRover autopilot, each on the axle model and on MuJoCo. The F-150 has one entry on each. On MuJoCo, a truck can roll over. The badge then shows
  *rolled over*, and the truck stays there until *Reset vehicle*.
- **World view**:
  - The vehicle: for the Ackermann, a body with steered front wheels. For the skid-steer, a body, two sides, and an
    arrow for each side proportional to its speed.
  - The estimate of the position: a cross, and an ellipse of two standard deviations when it is large enough to see. It
    is amber in dead reckoning. `perfect` shows none.
  - The trail of the vehicle, and the course shaded by planned speed.
  - A tolerance ring for each waypoint, marked ✓ or ✗ after the vehicle passes it. A suggested waypoint is a small
    hollow mark with no ring.
  - The pending route, dashed and shaded by planned speed, with a red cross at an impasse.
  - The MPC reference (orange dots, one for each horizon step) and the predicted trajectory of the MPC (aqua), on top.
  - In heading mode, an arrow for the commanded direction.
  - The planner's costmap (`C` or the *costmap* checkbox shows or hides it): one square for each cell. Graded cost
    goes from clear (free) through yellow to red. Inscribed cells are dark red, lethal cells magenta, and unknown
    cells grey. The layer shows the sensed ground that a block adds to the map and the ground that the vehicle learns.
    The planner's map starts with a fixed area (`costmap.min_x` to `max_y`) and grows to cover each route and the
    vehicle (`costmap.growth`). For a route in a box of more than 1 km², it covers a strip of 60 m on each side of the
    route, and the planner finds ways around on that strip only. A large map shows several cells as one square.
  - The guidance's local map (`L` or the *local map* checkbox): the square around the vehicle (`costmap.local_size`, or `local_map.size` of the vehicle)
    where the guidance checks its course for lethal ground, in the same colors, with a dashed magenta edge. It moves
    with the vehicle, and the view asks for it at most twice a second.
  - The corridor of [cheaper ground beside the route](traversability.md#cheaper-ground-beside-the-route), as a lime band
    around the course and around a route that waits for approval, while the switch *cheaper ground* is on. The lime line
    is the path that the vehicle follows beside its route. The readout gives the distance to the side.
  - The zones: a keep-out zone is filled red, and a keep-in zone has a green edge.
- **Zones** (the *Zones* button): a panel with the list of the zones. *Draw keep-out zone* and *Draw keep-in zone* start a
  new one: click the map for each corner. *Edit* opens a zone again. A click on an edge adds a corner there, a drag moves a
  corner, and a right-click removes the corner under the mouse, or the last one. Nothing changes for the vehicle until
  *Save*; then it obeys the zones at once, also while it drives. *Delete* asks first. *ZONE BREACH* in the state badge
  means that the vehicle is in a keep-out zone or outside the keep-in zones; the tooltip says which. The zones last until
  the end of the session or a teleport. To keep them, save `GET /api/config`.
- **Driver HUD** (bottom left of the world view; `H` or the *HUD* checkbox shows or hides it):
  - A steering wheel that turns with the steering, full lock at 135°. The arc fills toward the turn and turns amber
    at full lock. A white ring marks the commanded steering. For the skid-steer, the wheel shows the yaw rate.
  - Brake and gas bars: the drive as a fraction of the brake and drive limits, with a dashed mark for the command.
  - A speedometer with the target speed as an orange tick. The scale grows to fit and does not shrink.
  - Lamps: *SLIP* when the tires slide sideways more than 0.3 m/s, *GRIP* on slick ground, *ARRIVED* at the end of
    an open route, *E-STOPPED* while the emergency stop is latched, and the grade. The gear shows under the wheel.
- **Charts** (rolling 20 s, with a shared crosshair when you hover over a chart):
  - speed and target
  - turn input and command, with ±limit: steering angle for the Ackermann, yaw rate for the skid-steer
  - acceleration and command, with limits
  - cross-track error
  - heading error
  - QP solve time
  - elevation
  - grade along the heading.
- **Waypoint objectives** table: each passed waypoint by route and index, its closest approach, and whether it was
  within tolerance. Suggested waypoints show grey as *near* or *wide*, not scored.
- **Approval panel** (top right, while a route waits): replace or append, the verdict, the number of waypoints, the
  length, the time from rest, and how far the vehicle can go beside the route. *Approve* (key `A`) sends it to the vehicle, *Edit* drops it and opens its points for
  editing, *Reject* drops it.
- **Controls**:
  - *Waypoints* tab: select a preset, or use *Draw waypoints*. Click to add a point, shift-click a point to change it
    between required and suggested, right-click to undo, choose *replace* or *append*, and click *Send*. *Most offset*
    sets less room beside this route than the vehicle allows. The
    *auto-approve* checkbox sends each route to the vehicle with no approval. In *Enter coordinates*, add `suggested`
    after a point to make it a breadcrumb. *Clear waypoints* drops the route, the route that waits and the trail, and
    opens an empty draft on the clean view. It is available when the vehicle is at rest; Park stops it.
  - *cheaper ground* checkbox: lets the vehicle go beside its route. It is the knob `shift_enabled` of the vehicle.
  - *Heading & speed* tab: sliders or arrow keys.
  - Buttons: *Pause*/*Step*, *Reset*, and *Disturb* (moves the vehicle 1.5 m sideways and 14° off heading).
  - Mouse: scroll to zoom, drag to pan. A pan turns off follow mode, and `F` turns it on again.
- **Sensors**: select the sensor set, and switch each sensor off and on while the vehicle drives. A sensor that is off
  gives no readings, as with its cable pulled, and the vehicle drives on with the others. The panel starts with `rtk`
  (`visualizer_sensor_set`). With *Navigation filter* off, the program of
  the vehicle's own filter stops, and the vehicle drives on
  at half its speed with the estimate of the autopilot's filter, until it stands and its own filter works again. With
  `perfect`, the simulator gives the true position and heading, so GNSS and compass are grey, and the vehicle senses the ground around it, which the other sets do not. A change of the set starts the estimator again, which stops a moving vehicle for a moment. *Estimate* shows what
  the position comes from, its standard deviations, its age, and how many fixes the estimator rejected. With GNSS off it
  reads *wheels carry speed*, and with the wheel speed off too *dead reckoning*. The vehicle drives slower as the
  position gets less certain, then it stops (*position lost*) until GNSS is back. With the IMU off the estimate reads
  *stale* and the vehicle stops by the emergency stop (*e-stopped · state lost*). In guided mode the autopilot has its
  own sensors, and all are grey. *Estimate* shows the quality that the autopilot states.
- **Tuning knobs**: you can change each parameter in [Tuning knobs](tuning.md) while the simulation runs. The panel shows the knobs for the
  active vehicle type. A • marks each changed knob, and *Restore defaults* resets them all.

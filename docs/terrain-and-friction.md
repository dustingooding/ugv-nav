# Terrain and surface friction

## Terrain

Terrain is a smooth height field `h(x, y)` over the `map` frame: a constant grade plus Gaussian hills and hollows
(`control::Terrain`). It has analytic gradients, so the plant and the MPC linearization can both use it. The
Ackermann vehicle is a rigid body on two axles, and the skid-steer is a rigid body on two sides. Both ride the surface
in 3D.

| Effect | Plant (true vehicle) | MPC prediction (`TerrainAwareModel<Kinematics>`) |
|---|---|---|
| Grade | gravity along the surface, `g sin θ` downhill | the *current* local gradient (IMU), with its easing trend |
| Rolling resistance, drag | `C_rr` × normal load, `½ρ C_dA v²/m` | the same body parameters, plus a learned unmodeled load |
| Horizontal motion | surface speed × cos θ | the same |
| Traction | brush-model tire force within μN | a friction polygon within the learned grip |
| Power | drive ≤ P / (m v) | the speed planner |
| At rest on a slope | the brakes hold the vehicle if they can grip | a soft `v ≥ 0` keeps the QP feasible |

**The controller holds no terrain map.** The planner uses the map, and the speed profile of the guidance uses the ground
under the course. The local MPC uses only local measurements.
Each control cycle, the control runtime sets the terrain of the prediction model to a *constant-gradient plane*. The
plane is the ground slope of the state estimate (`StateEstimate::slope`), which comes from the attitude. It also
passes the slope trend of the estimate (the pitch rate over the speed), and the model follows that trend only toward
level. This is adaptive
MPC: it predicts the consequences of the present conditions. On a constant incline the prediction is exact. Over a
crest, the trend lets the controller see the climb ease off. As a descent steepens, the controller brakes a little
late, because only a map can show how far the steepening continues.

The controller uses the grade in these ways:

- **The acceleration input is the drive acceleration.** The model subtracts the road load, and the feedforward adds it
  back (`MotionModel::feedforward_acceleration`). The controller thus plans a climb in advance.
- **Grade-aware speed planning.** The forward and backward passes of the speed profile use the net acceleration that
  is available: `min(comfort cap, min(drive limits) − road load)`, and the same for braking. The plan holds speeds
  that the drive can reach uphill and that the brakes can shed downhill. Before an impassable slope, the plan goes to
  zero.
- **Reachable speed reference.** In waypoint mode the reference speed starts at the measured speed. It ramps toward the
  profile at the available acceleration.
- **Rate cost relative to imposed changes.** The jerk and turn-rate weights apply only to input changes beyond the
  imposed changes. The environment imposes road-load changes over a crest and curvature changes along the path. Grade compensation
  thus has no smoothing cost. Changes of the speed plan and feedback corrections keep the cost.
- **Soft speed bounds.** `0 ≤ v ≤ v_max` has a slack with a penalty. The QP stays feasible when the prediction shows
  that the vehicle cannot hold the slope.

The *Terrain-aware prediction* knob (or `--terrain-unaware`) makes the controller and the planner use flat ground.
The plant still drives the terrain. On a constant incline the local-grade controller holds speed with a steady-state
error near zero. A flat-ground controller has a constant speed deficit there (`tests/test_closed_loop.cpp`).

## Surface friction and sliding

Friction is a property of the surface: a field of grip and rolling-resistance multipliers over the `map` frame
(`control::SurfaceField`). It is independent of the height field. Flat ground can be slick, and a hill can have good
grip. **Grip limits the vehicle only when something demands force:** drive, braking or cornering. A vehicle that coasts
straight on flat ice keeps its speed. The ice affects it when it brakes or turns.

Both plants are rigid bodies on ground contacts (`sim::step_wheeled_body`). Each contact has its own load and the grip of
the ground under it, and the yaw rate comes from the moments of the contact forces.

- **Ackermann:** the contacts are the two axles, each with its own wheel speed. The drivetrain splits the drive between
  them.
- **Skid-steer:** the contacts are the front half and the rear half of each side's ground patch. A motor holds the speed
  of each side, within its force and power. In a turn the ends of the patches slide sideways (scrub), so the body yaws
  slower than the side speeds ask.

Both use the same tire behavior:

- **Brush-model slip curve.** A tire passes force only when it slips. A light force needs a slip proportional to the
  force. Near the grip limit μN the curve bends over, and past its peak the force decreases toward a sliding fraction
  of the grip. Sides keep their grip to a higher slip and lose less of it when they slide.
- **Combined slip.** The force along the heading (drive or braking) and the force across it (cornering, the pull of a
  side slope) share the grip. When the demand exceeds the grip, the vehicle slides. It understeers wide on a slick
  corner, or drifts downhill across a side slope.
- **Wheel spin and lockup.** Torque-driven wheels spin or lock when the drive is more than the slide can pass. The
  plants have no traction control and no ABS.
- **Understeer and oversteer (Ackermann).** A front axle that cannot carry its cornering force slides, and the vehicle
  turns less than its steering asks. A rear axle that locks, spins or passes its grip slides out, and the vehicle turns
  more. The vehicle geometry (center of mass, inertia, IMU mount, axle contacts) is a set of poses in `base_link`.

The vehicle learns the surface from local sensors (`control::GroundEstimator`):

- On ground that it did not feel yet, it starts with a low grip estimate and raises it while the ground holds.
- The wheel slip shows the grip before a slide occurs, because the slip grows faster than the drive near the limit.
- A confirmed slide drops the estimate at once to the grip that the IMU shows.

A **friction polygon** in the QP keeps the drive and the lateral force within a margin of the learned grip. Each cycle,
guidance replans the speeds ahead within the learned grip, so the vehicle slows before corners on slick ground. A
disturbance estimator learns an unmodeled longitudinal load, such as the drag of mud, from the speed error.

**Surface presets:** `dry`, `wet`, `ice`, `mud`, `ice_patches`, `mud_patches`, `stream` (`--surface NAME`, or the UI selector).
A surface has a base condition, round `patches` with a soft falloff, and `strips`: lines of `[x, y]` points with a
`width`, on which the condition is uniform, and a soft `edge` beside it. `stream` has less grip and four times the
rolling resistance of dry ground. The model has no drag of the water that grows with the speed or the depth.
The world view tints slick ground blue and sticky ground orange. The readout shows the surface grip and the lateral slip below the vehicle.

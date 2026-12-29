# Traversability map, zones and route search

## Traversability map

The planner builds a costmap of the ground for the active vehicle. It uses the nav2 cost
values: 0 free to 252 very expensive, 254 lethal. The `costmap` section of `settings.json` sets its area, cell size, inflation
and cost weights. Each terrain and surface file has a `confidence` from 0 to 1 (default 0.6): how well the planner
knows that ground. Only ground known with at least `lethal_confidence` (default 0.9) can be lethal. Below it, ground
that the vehicle cannot cross is very expensive, not lethal. A route is impassable where the vehicle outline covers
ground that the map calls lethal, whatever its confidence, and the planner searches a way around. [DESIGN.md](../DESIGN.md) ("Confidence from source to cell")
gives the rules from a source to a cell, with a worked example.

A cell costs as the best estimate of its ground. Uncertainty does not make it more expensive by itself. Where no source
knows the ground, the planner assumes level, wet ground (`costmap.ground.unknown`). With `costmap.ground.risk` above 0, a
cell costs as ground that is that many standard deviations worse than the estimate, so route search prefers ground that is
well known. Both are also [knobs](tuning.md).

The route preview and the headless report give the route cost (mean and highest). To set the confidence for one run:

```sh
vehicle_sim --headless --terrain cliffs --set terrains.cliffs.confidence=1 --set surfaces.dry.confidence=1
```

## Zones

A file in `config/zone_sets/` declares keep-out and keep-in zones as polygons in the map frame. The vehicle
outline, not only `base_link`, stays outside each keep-out zone and inside the union of the keep-in zones. Keep-in zones
that the vehicle drives between must overlap. The planner keeps `costmap.zone_margin` (default 1 m) from the zone edges,
and route search goes around a zone. A route that starts in a zone may leave it, but not come back. `zone_set` in
`settings.json` names the active set (default none).

The guidance checks the zones too, at their edges with no margin. On a route and on a heading command, the vehicle stops
`lethal_margin` (default 1 m) and two standard deviations of its position short of a zone and holds there (BLOCKED). A
heading command never turns to go around a zone. When a zone is nearer than the planned braking, the vehicle brakes as hard as it can. When the vehicle is in a
keep-out zone or outside the keep-in zones (ZONE BREACH), it makes an urgent stop and holds. The breach is not latched.
It ends when the zones change, or when the vehicle drives out on a route or a heading command that it took while it was in
the zone. A heading command drives it out from a stop, at `guidance.nudge_speed` (default 1 m/s) at most, and only when it
leads out of the zone. The emergency stop is separate. The Warthog turns in place away from a zone in front of it. The
F-150 and the X-Maxx have no reverse, so one that stopped nose-in short of a zone can lack the room to turn away.

## Zone changes while the vehicle drives

`POST /api/zones`, or a `zones` step of a mission, replaces the zones. The
guidance obeys them at once: the vehicle stops short of a new zone on its course, and the planner searches a way around.
A route that waits for approval gets a new verdict. When a zone comes over the vehicle, or a keep-in zone no longer holds
it, the vehicle makes an urgent stop. The planner then proposes the cheapest way out, forward only, through the approval
gate. That way ends on clear ground: send the next route from there. The zones of the session are in `GET /api/config`,
as the zone set `session`. Waits for `breach` and `clear` follow the zone state in a mission.

```sh
# Around the pond that lies across the route.
vehicle_sim --headless --set zone_set=yard --mission tests/missions/zone_detour.json
```

## Local map

The guidance also checks its course on a local map that moves with the vehicle (`costmap.local_size`, default a 60 m
square, with the cells of the planner's map). A vehicle can have its own size and cells (`local_map` in the vehicle file):
the X-Maxx has 0.25 m cells on a 40 m square, because a cell of 0.5 m is about as wide as the truck. Its ground comes from three sources:

- **The planner's map:** the planner sends a snapshot of the ground around the vehicle at the start, each time the
  vehicle is 50 m from the middle of the last one, and when its map changes. The snapshot covers 70 m past the local map
  on each side. It holds what the map states and what the vehicle learned on earlier drives, but no reading of this
  drive, so that no reading counts twice. No earlier drive is saved yet, so that part is empty.
- **Sensing:** the terrain and the surface within `costmap.sensing.range` (default 45 m, which reaches the corners of the
  local map). What the vehicle saw replaces the planner's map there, and stays known while it is on the local map.
  `costmap.sensing.confidence` sets how well the vehicle senses. A sensor set states whether it sees the ground
  (`senses_ground`): `perfect` does, and the realistic sets do not, because none of them has a sensor for it.
  `costmap.sensing.enabled` overrides it with `true` or `false`. With sensing off, the range and the confidence have no
  effect.
- **Learned ground:** the readings of this drive (see below).

A correction of the position does not move the ground that the vehicle sensed or learned: it stays beside the vehicle, and
the planner's map moves under it (see [coordinate frames](coordinate-frames.md)).

Ground that no source knows is not lethal. When the vehicle outline would cover lethal ground ahead, the vehicle stops
`lethal_margin` (default 1 m) and two standard deviations of its position short of that place and holds there on the
brakes. It goes on when the ground clears or a new route comes. The visualizer badge shows STOPPING · LETHAL and then
BLOCKED · LETHAL. The headless report gives a `blocked:` line. The route cost does not set the speed.

The grip and the rolling resistance that the vehicle sensed or learned do set its speed, in the place of those of the
planner's map: it slows for a turn or a stop on ice that the map does not have, and it drives faster where the map has ice
and the ground is dry. The grip that the vehicle felt stays the limit. On a straight, ice alone does not slow the vehicle.
Three settings of the guidance of a vehicle, from 0 to 1, set how much of the difference from the map counts:
`worse_ground_share` (default 1) for worse ground, `better_ground_share` (default 1) for better ground that it sensed, and
`better_learned_share` (default 0) for better ground that it only learned from its tires. Those readings can be too high,
and on ice that is not safe.

This holds on a route and on a heading command. The confidence that it needs differs:

- **On a route:** the ground must be lethal on the local map, with a confidence of at least `lethal_confidence`
  (default 0.9). The planner already checked the route against ground of less confidence.
- **On a heading command:** no planner checked the way, so the vehicle stops for ground that the local map calls lethal
  with any confidence. The preset maps have a confidence of 0.6, so with them a heading command stops short of a cliff.
  The map shows such ground as very expensive, not lethal. When the map is wrong, for example when it states ice on a
  slope that is dry, the vehicle stops where it could drive. Send a route to go on.

A heading command still drives over a cliff that no source knows. The headless report then says
`drove over lethal ground` and fails.

## Cheaper ground beside the route

A vehicle can leave its route a little for cheaper ground beside it, for example when a stream runs along the route. The
guidance chooses this shift on the local map every 0.5 s, and comes back to the route after it. The route stays the
approved one: progress, waypoints and laps count along it. This is on for each vehicle. The section `guidance.shift` of a vehicle
file sets it:

- `enabled`: the switch, `true` in the shipped vehicle files.
- `most_offset`: the most distance to each side of the route. It is 2.5 vehicle widths: 5.1 m for the F-150, 3.5 m for the
  Warthog and 1.35 m for the X-Maxx.
  A route can set less, with `most_offset` in its [request](http-api.md#routes-and-zones), in a waypoint file or in a mission
  step. A replanned route keeps the limit, and an appended one takes the lower of the two.
- `worse_than_planned` (default 0.15): the vehicle leaves its route only where it found less grip or more drag there than
  its map says, by this share. The planner already judged the ground that its map holds.
- `least_confidence` (default 0.5): how well the vehicle must know the ground beside the route.
- `least_gain` and `offset_price`: how much cheaper the way must be, and the price of each meter beside the route.
- `waypoint_share` (default 0.5): at a required waypoint, the shift is within this share of the waypoint tolerance.

The vehicle does not take a shift onto lethal ground, into a zone, or through a turn that it cannot make. It also does not
go around lethal ground or a zone on its route: it stops short of that, and the planner searches a way around. With no sensing, it knows only
the ground that it drove on and the map of the planner, so it finds a stream only by driving into it.

```sh
# The map does not hold the stream. The vehicle sees it and drives beside it.
vehicle_sim --headless --vehicle warthog --surface stream --set map_surface=dry --mission tests/missions/stream.json
```

The cost of the ground counts on the heading of the route: up a slope, mud costs more than on the level, although gravity
carries the vehicle through it on the way down.

An approved route approves its corridor: `most_offset` to each side, with less room at a required waypoint. The
[visualizer](visualizer.md) shows the corridor before the approval. The headless report gives the most distance to each side (`beside the route on cheaper ground`). The start of a shift is a
turn, so on ice the vehicle can slide there.

## Route search

A leg of a route that is impassable as drawn is searched around the impasse (a hybrid A* at the
vehicle's turning radius). Search avoids ground that the vehicle cannot pass, whatever its confidence. The planner
judges what is passable on the grip of the map. The grip that the vehicle learned sets its speed. Before a steep climb,
that can hold the vehicle at rest until it learns more grip. Each searched pose keeps a share of the grip, the drive and
the brakes free (`costmap.search.margin`, default 0.4) when a path with that margin exists. The route still passes every
waypoint of the operator. A traversable leg stays as drawn. The preview draws the searched course over the route as
drawn, and the approval panel names the changed legs and the added length. The guidance can find lethal ground on its
course that the planner's map did not know. The planner then puts it on its map and sends the rest of the route,
searched around it, through the approval gate. When the vehicle holds for 5 s before an impasse, the planner also
searches the rest of the route. It sends that route if there is a way around. The way around starts at a place on the
course where the vehicle can stop. The vehicle drives on to that place and waits there for the planner and for the
approval, so the way around fits also when it comes late. `costmap.search` sets the cost penalty and the spacing of the searched waypoints.

## Learned ground

What the vehicle measures of the ground goes onto the planner's map. A slide or the slip of the tires gives the grip
there, grip that the tires delivered without a slide gives a least grip, and the rolling resistance beyond the
vehicle's model gives the drag. Each reading has a standard deviation from the declared tolerances of its sensors
(`acceleration_tolerance`, `grade_tolerance` and the speed and slip tolerances in the vehicle's `ground_estimator`
section, and the position standard deviation of the state estimate, at least `costmap.learned.position_tolerance`).
The confidence on the map comes from it, so the planner trusts a precise reading more than a rough one. Learned ground
makes the cells more expensive, and search avoids them, but it makes nothing impassable: a slide reads the grip of a
sliding tire, which is less than its peak. The same readings go onto the local map of the guidance at once. The
learned ground stays for the session, also when the zones change, and goes when the vehicle, terrain or surface
changes.
`map_surface` gives the planner a wrong map, to see the vehicle learn the difference:

```sh
# The map holds dry ground where the incline has ice patches. The report gives the least grip learned.
vehicle_sim --headless --vehicle f150 --terrain incline --surface ice_patches --set map_surface=dry \
  --mission tests/missions/learned_ice.json
```

With `--set costmap.sensing.enabled=false`, the local map starts dry too, and shows ice only where the vehicle drove.

```sh
# The map holds dry ground where all of the ground is ice. The vehicle senses it ahead, and keeps to its path.
vehicle_sim --headless --vehicle x_maxx --scenario slalom --surface ice --set map_surface=dry --sensors rtk \
  --set costmap.sensing.enabled=true
```

The surface `stream` has a narrow stream along a straight route, with dry ground beside it:

```sh
# The map does not hold the stream. The vehicle must stay on its route, so it drives through the stream.
vehicle_sim --headless --vehicle warthog --surface stream --set map_surface=dry --mission tests/missions/stream.json \
  --set vehicles.warthog.guidance.shift.enabled=false
```

## Cliff missions

The missions `tests/missions/lethal_cliff*.json` drive an F-150 on a lane beside the cliff:

```sh
# Straight over the cliff, on the shipped confidences: search goes around it by a ramp.
vehicle_sim --headless --vehicle f150 --terrain cliffs --mission tests/missions/over_cliff.json
# The planner knows the cliff: search changes the leg beside the wall before the drive.
vehicle_sim --headless --vehicle f150 --terrain cliffs --set terrains.cliffs.confidence=1 \
  --set surfaces.dry.confidence=1 --mission tests/missions/lethal_cliff.json
# Only the vehicle senses the cliff: it finds the block ahead and replans.
vehicle_sim --headless --vehicle f150 --terrain cliffs --set costmap.sensing.enabled=true \
  --set costmap.sensing.confidence=1 \
  --mission tests/missions/lethal_cliff.json
```

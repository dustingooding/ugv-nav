"use strict";

const DEG = 180 / Math.PI;
const CHART_WINDOW_SECONDS = 20;
const TRAIL_SECONDS = 40;
const MAX_SAMPLES = 2000;
const STOPPED_SPEED = 0.1;// [m/s] below this the vehicle counts as at rest

const css = getComputedStyle(document.documentElement);
const color = (name) => css.getPropertyValue(name).trim();
const COLORS = {
  surface: color("--surface-1"),
  grid: color("--grid"),
  gridMajor: color("--grid-major"),
  textPrimary: color("--text-primary"),
  textSecondary: color("--text-secondary"),
  series1: color("--series-1"),
  series2: color("--series-2"),
  series3: color("--series-3"),
  limit: color("--limit"),
  good: color("--good"),
  critical: color("--critical"),
  warning: color("--warning"),
  corridor: color("--corridor"),
  vehicle: color("--vehicle"),
};
// Sequential blue ramp (reference palette steps 650 -> 150) for planned speed along the path.
const SPEED_RAMP = ["#0f4a96", "#1757ac", "#2370cd", "#338ced", "#6aabf1", "#9dc8f7", "#b6d5f8"];

// Web Mercator (EPSG:3857) basemap tiles. The world spans [-EXTENT, +EXTENT] meters on each axis.
const MERCATOR_RADIUS = 6378137;
const MERCATOR_EXTENT = Math.PI * MERCATOR_RADIUS;
const TILE_SIZE = 256;
const MAX_TILE_ZOOM = 19;// OpenStreetMap's deepest raster level
const MAX_TILE_CACHE = 400;

const state = {
  frame: null,
  course: { version: -1 },
  samples: [],
  trail: [],
  camera: { x: 0, y: 0, scale: 6 },
  follow: true,
  editing: false,
  draft: [],// [x, y, kind]
  pending: { version: -1, preview: null },
  knobDefaults: {},// per vehicle: { key: value }
  terrain: { version: -1, image: null, contours: null, interval: 1, window: null },// window: the area with real elevation
  surface: { version: -1, image: null },
  costmap: { enabled: false, version: -1, image: null, grid: null },
  // The guidance's local map. It moves with the vehicle, so the UI asks for it at most every LOCAL_MAP_INTERVAL ms.
  localCostmap: { enabled: false, version: -1, image: null, grid: null, loading: false, last: 0 },
  basemap: { enabled: true, tiles: new Map() },
  vehicle: null,
  lastTime: -1,
};

const $ = (id) => document.getElementById(id);
const hud = createHud($("hud"));
const zones = createZones({
  api,
  worldToScreen: (x, y) => worldToScreen(x, y),
  colors: COLORS,
  onEditStart: () => { setEditing(false); showCoordinates(false); },
});

const sensors = createSensorPanel({ api });

async function api(path, body) {
  const response = await fetch(path, body === undefined ? {} : {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  // Read the body as text first. An empty or non-JSON response (for example a 404 from an old server without this
  // route) then gives a clear error, not a parse error from response.json().
  const text = await response.text();
  let payload = null;
  if (text) {
    try {
      payload = JSON.parse(text);
    } catch {
      /* payload stays null. The code below handles it. */
    }
  }
  if (!response.ok) throw new Error((payload && payload.error) || `${response.status} ${response.statusText}`);
  if (payload === null) throw new Error(`${path}: expected JSON, got an empty response`);
  return payload;
}

// ---------------------------------------------------------------- telemetry stream

function connect() {
  const source = new EventSource("/api/stream");
  source.onopen = () => setChip("chip-connection", "live", "good");
  source.onerror = () => setChip("chip-connection", "reconnecting…", "bad");
  source.onmessage = (event) => handleFrame(JSON.parse(event.data));
}

function handleFrame(frame) {
  if (frame.t < state.lastTime) {
    state.samples = [];
    state.trail = [];
  }
  state.lastTime = frame.t;
  state.frame = frame;

  if (frame.mission.course_version !== state.course.version) refreshCourse();
  if (frame.pending_version !== state.pending.version) refreshPending(frame.pending_version);
  if (frame.terrain_version !== state.terrain.version) refreshTerrain(frame.terrain_version);
  if (frame.terrain_version !== state.surface.version) refreshSurface(frame.terrain_version);
  if (state.costmap.enabled && frame.costmap_version !== state.costmap.version) refreshCostmap(frame.costmap_version);
  if (state.localCostmap.enabled && frame.local_costmap_version !== state.localCostmap.version) refreshLocalCostmap();
  if (frame.zones_version !== zones.version()) zones.refresh(frame.zones_version);
  if (frame.vehicle.kind !== state.frameVehicle) {
    state.frameVehicle = frame.vehicle.kind;
    turnChart.setTitle(frame.vehicle.turn_label, frame.vehicle.turn_unit);
    state.samples = [];
  }

  const last = state.samples[state.samples.length - 1];
  if (!last || frame.t > last.t) {
    state.samples.push(toSample(frame));
    if (state.samples.length > MAX_SAMPLES) state.samples.shift();
    state.trail.push({ t: frame.t, x: frame.vehicle.x, y: frame.vehicle.y });
    while (state.trail.length && state.trail[0].t < frame.t - TRAIL_SECONDS) state.trail.shift();
  }
  updateStatus(frame);
  followWithElevation(frame.vehicle);
  sensors.update(frame);
  if (!$("hud").hidden) hud.update(frame);
}

function toSample(frame) {
  return {
    t: frame.t,
    speed: frame.vehicle.speed,
    targetSpeed: frame.target.speed,
    elevation: frame.vehicle.elevation,
    grade: frame.vehicle.grade,
    turn: frame.vehicle.turn,
    turnCommand: frame.command.turn,
    turnLimit: frame.vehicle.turn_limit,
    acceleration: frame.vehicle.acceleration,
    accelerationCommand: frame.command.acceleration,
    accelerationLimit: frame.limits.acceleration,
    decelerationLimit: -frame.limits.deceleration,
    lateral: frame.errors.lateral,
    heading: frame.errors.heading * DEG,
    solveMs: frame.solver.solve_ms,
    iterations: frame.solver.iterations,
  };
}

async function refreshCourse() {
  const version = state.frame.mission.course_version;
  state.course.version = version;
  try {
    state.course = await api("/api/course");
  } catch (error) {
    console.error(error);
  }
}

async function refreshPending(version) {
  state.pending.version = version;
  try {
    const preview = await api("/api/pending");
    state.pending.preview = preview.pending ? preview : null;
  } catch (error) {
    console.error(error);
  }
  updateApproval();
}

// ---------------------------------------------------------------- status & panels

function setChip(id, text, tone) {
  const chip = $(id);
  chip.textContent = text;
  chip.className = "chip" + (tone ? ` ${tone}` : "");
}

function updateStatus(frame) {
  setChip("chip-time", `t = ${frame.t.toFixed(1)} s${frame.paused ? " (paused)" : ""}`, frame.paused ? "warn" : "");
  setChip("chip-mode", frame.mode === "waypoints" ? "waypoint following" : "heading & speed");
  const solver = frame.solver;
  const rejection = solver.check && solver.check !== "accepted" ? `, rejected: ${solver.check}` : "";
  setChip("chip-solver", `QP ${solver.ok ? "✓" : "✗"} ${solver.status}${rejection} · ${solver.iterations} it · ${solver.solve_ms.toFixed(2)} ms`,
    solver.ok ? "good" : "bad");
  $("btn-pause").textContent = frame.paused ? "Resume" : "Pause";
  $("btn-pause").classList.toggle("paused", frame.paused);
  const moving = Math.abs(frame.vehicle.speed) >= STOPPED_SPEED;
  $("btn-clear-route").disabled = moving;
  $("btn-clear-route").title = moving ? "Stop the vehicle first (P: Park)" : "Drop the route and draw a new one on a clean view";
  updateGuidance(frame);
  updatePlanner(frame);

  const v = frame.vehicle;
  const rows = [
    ["speed", `${v.speed.toFixed(2)} m/s`],
    ["target speed", `${frame.target.speed.toFixed(2)} m/s`],
    ["heading", `${normalizeDegrees(v.yaw * DEG).toFixed(1)}°`],
    ["heading error", `${(frame.errors.heading * DEG).toFixed(2)}°`],
    [v.turn_label.toLowerCase(), `${v.turn.toFixed(1)} ${v.turn_unit}`],
    ["drive / net accel", `${v.acceleration.toFixed(2)} / ${v.net_acceleration.toFixed(2)} m/s²`],
  ];
  rows.push(["elevation / grade", `${v.elevation.toFixed(2)} m / ${v.grade.toFixed(1)}%`]);
  rows.push(["grip / lateral slip", `${v.grip.toFixed(2)} / ${v.slip.toFixed(2)} m/s`]);
  rows.push(["lat, lon", `${v.wgs84[0].toFixed(7)}, ${v.wgs84[1].toFixed(7)}`]);
  rows.push(["elevation", `${v.elevation.toFixed(2)} m`]);
  if (v.kind === "skid_steer") {
    rows.push(["left / right side", `${v.left_side.toFixed(2)} / ${v.right_side.toFixed(2)} m/s`]);
    rows.push(["speed setpoint / lead", `${v.speed_setpoint.toFixed(2)} / ${(v.speed_setpoint - v.speed).toFixed(2)} m/s`]);
  }
  if (frame.mode === "waypoints") rows.splice(4, 0, ["lateral error", `${frame.errors.lateral.toFixed(3)} m`]);
  $("corridor-legend").hidden = !(frame.guidance.shift.corridor > 0);
  if (frame.guidance.shift.corridor > 0) rows.splice(5, 0, ["beside the route", shiftText(frame.guidance.shift.offset)]);
  $("readout").innerHTML = rows.map(([k, val]) => `<div class="row"><span>${k}</span><span>${val}</span></div>`).join("");

  updateMission(frame.mission);
}

function shiftText(offset) {
  if (Math.abs(offset) < 0.05) return "0.0 m";
  return `${Math.abs(offset).toFixed(1)} m to the ${offset > 0 ? "left" : "right"}`;
}

function updateGuidance(frame) {
  const guidance = frame.guidance;
  if (document.activeElement !== $("auto-approve")) $("auto-approve").checked = frame.auto_approve;
  $("btn-estop-release").hidden = !guidance.emergency_stopped;
  const drive = document.querySelector('#gear button[data-gear="drive"]');
  drive.disabled = guidance.emergency_stopped;
  drive.title = guidance.emergency_stopped ? "Release the emergency stop first" : "G: follow the route";
  const [text, tone, detail] = vehicleState(frame);
  const badge = $("vehicle-state");
  badge.textContent = text;
  badge.title = detail || text;
  badge.className = "state-badge" + (tone ? ` ${tone}` : "");
}

// What the planner does while no route waits for approval.
function updatePlanner(frame) {
  const text = frame.planning ? "The planner searches a route…" : frame.planner_error && `The planner ${frame.planner_error}`;
  $("planner-panel").hidden = !text || frame.pending;
  $("planner-text").textContent = text || "";
}

function blockName(guidance) {
  const names = { lethal_ground: "lethal", keep_out: "keep-out", keep_in: "keep-in" };
  return names[guidance.blocked.kind] || "lethal";
}

// What the vehicle does now, as a state word, its tone and a detail for the tooltip.
function vehicleState(frame) {
  const guidance = frame.guidance;
  if (frame.vehicle.rolled_over) {
    return ["rolled over", "bad", "The vehicle tipped over, and the simulation waits. Reset the vehicle to drive again"];
  }
  if (guidance.emergency_stopped) {
    const causes = { solver: "e-stopped · solver", state: "e-stopped · state lost" };
    return [causes[guidance.emergency_stop_cause] || "e-stopped", "bad"];
  }
  if (guidance.gear === "park") return guidance.parked ? ["parked", ""] : ["stopping", "warn"];
  if (guidance.zone_breach) {
    const zone = guidance.zone_breach === "keep_out" ? "in a keep-out zone" : "outside the keep-in zones";
    return ["zone breach", "bad", `The vehicle is ${zone}`];
  }
  if (guidance.position_lost) {
    return ["position lost", "bad", "The position is too uncertain. The vehicle goes on when it is back"];
  }
  if (guidance.arrived) return [`arrived · route ${guidance.route}`, "good"];
  if (guidance.held_short) return [`blocked · ${blockName(guidance)}`, "bad"];
  if (guidance.blocked) return [`stopping · ${blockName(guidance)}`, "warn"];
  if (guidance.hold) return ["holding", ""];
  if (frame.estimate && frame.estimate.from_backup) {
    return ["filter failed", "warn",
      "The navigation filter failed. The vehicle drives on slower with the estimate of the autopilot's filter"];
  }
  return [frame.mode === "waypoints" ? `driving · route ${guidance.route}` : "driving", "good"];
}

function formatDuration(seconds) {
  if (seconds === null || seconds === undefined) return "never (the vehicle cannot start it)";
  return seconds < 90 ? `${seconds.toFixed(0)} s` : `${(seconds / 60).toFixed(1)} min`;
}

// The legs that route search changed, for the approval panel.
function searchText(legs) {
  const point = ([x, y]) => `(${x.toFixed(0)}, ${y.toFixed(0)})`;
  const items = legs.map((leg) => `${point(leg.from)} to ${point(leg.to)} +${leg.added_length.toFixed(1)} m`);
  return `route search changed ${legs.length === 1 ? "a leg" : `${legs.length} legs`}: ${items.join("; ")}`;
}

function impasseText(impasse) {
  const at = `at ${impasse.distance.toFixed(1)} m`;
  if (impasse.kind === "turn") return `a turn the vehicle cannot make ${at} (misses by ${impasse.miss.toFixed(1)} m)`;
  if (impasse.kind === "lethal_ground") return `lethal ground on the traversability map ${at}`;
  if (impasse.kind === "keep_out") return `a keep-out zone ${at}`;
  if (impasse.kind === "keep_in") return `the edge of the keep-in zone ${at}`;
  const name = { climb: "a climb", descent: "a descent", side_slope: "a side slope" }[impasse.kind] || impasse.kind;
  return `${name} of ${Math.abs(100 * impasse.grade).toFixed(1)}% ${at}`;
}

function updateApproval() {
  const preview = state.pending.preview;
  $("approval-panel").hidden = !preview;
  if (!preview) return;
  $("approval-title").textContent = preview.leaves_zone ? "Way out of the zone waiting for approval" : "Route waiting for approval";
  $("approval-mode").textContent = preview.mode;
  const verdict = preview.verdict;
  const element = $("approval-verdict");
  if (verdict.impasse) {
    element.textContent = `impassable: ${impasseText(verdict.impasse)}`;
    element.className = "approval-verdict bad";
  } else if (!verdict.ground_known) {
    element.textContent = "passable on the ground seen so far; the ground ahead is not known";
    element.className = "approval-verdict unknown";
  } else {
    element.textContent = "passable";
    element.className = "approval-verdict good";
  }
  const shape = preview.closed ? "closed loop" : "open route";
  const cost = preview.cost ? ` · cost ${preview.cost.mean.toFixed(0)} mean, ${preview.cost.highest.toFixed(0)} highest` : "";
  const drawnCount = preview.kinds.filter((kind) => kind !== "searched").length;
  $("approval-figures").textContent =
    `${drawnCount} waypoints · ${shape} · ${preview.length.toFixed(1)} m · from rest ${formatDuration(preview.time)}${cost}`;
  $("approval-corridor").hidden = !(preview.corridor > 0);
  $("approval-corridor").textContent =
    `the vehicle can go up to ${preview.corridor.toFixed(1)} m beside this route onto cheaper ground`;
  $("approval-search").hidden = preview.shaped.length === 0;
  $("approval-search").textContent = searchText(preview.shaped);
}

function recordRow(r) {
  const result = r.suggested
    ? `<td>${r.ok ? "near" : "wide"}</td>`
    : `<td class="${r.ok ? "result-ok" : "result-miss"}">${r.ok ? "✓ ok" : "✗ missed"}</td>`;
  return `<tr class="${r.suggested ? "suggested" : ""}"><td>${r.route} · ${r.index}</td><td>${r.lap}</td>` +
    `<td>${r.time.toFixed(1)}</td><td>${r.closest.toFixed(3)}</td>${result}</tr>`;
}

function updateMission(mission) {
  if (!("history" in mission)) {
    $("mission-summary").textContent = state.frame.mode === "waypoints" ? "No route" : "No waypoint mission (heading & speed mode)";
    $("records").innerHTML = "";
    return;
  }
  const status = mission.completed ? "completed" : `next waypoint <strong>${mission.next}</strong>`;
  const laps = state.course.closed ? ` · laps <strong>${mission.laps}</strong>` : "";
  $("mission-summary").innerHTML =
    `${status}${laps} · achieved <strong>${mission.achieved}/${mission.passed}</strong> within ${mission.tolerance.toFixed(2)} m`;
  $("records").innerHTML = state.frame.guidance.log.slice().reverse().map(recordRow).join("");
}

const normalizeDegrees = (deg) => ((deg + 540) % 360) - 180;

// ---------------------------------------------------------------- world view

const world = $("world");

function worldToScreen(x, y) {
  const { camera } = state;
  return [world.clientWidth / 2 + (x - camera.x) * camera.scale, world.clientHeight / 2 - (y - camera.y) * camera.scale];
}

function screenToWorld(px, py) {
  const { camera } = state;
  return [camera.x + (px - world.clientWidth / 2) / camera.scale, camera.y - (py - world.clientHeight / 2) / camera.scale];
}

function drawWorld() {
  const ratio = window.devicePixelRatio || 1;
  const width = world.clientWidth, height = world.clientHeight;
  if (world.width !== Math.round(width * ratio) || world.height !== Math.round(height * ratio)) {
    world.width = Math.round(width * ratio);
    world.height = Math.round(height * ratio);
  }
  const ctx = world.getContext("2d");
  ctx.setTransform(ratio, 0, 0, ratio, 0, 0);
  ctx.fillStyle = COLORS.surface;
  ctx.fillRect(0, 0, width, height);

  const frame = state.frame;
  if (frame && state.follow) {
    state.camera.x += (frame.vehicle.x - state.camera.x) * 0.15;
    state.camera.y += (frame.vehicle.y - state.camera.y) * 0.15;
  }

  drawBasemap(ctx, width, height);
  drawTerrain(ctx);
  drawSurface(ctx);
  drawCostLayer(ctx, state.costmap);
  drawCostLayer(ctx, state.localCostmap, true);
  drawGrid(ctx, width, height);
  zones.draw(ctx);
  drawCourse(ctx);
  drawPending(ctx);
  drawDraft(ctx);
  if (!frame) return;
  drawTrail(ctx);
  drawHorizon(ctx, frame);
  if (frame.mode === "heading_speed") drawHeadingCommand(ctx, frame);
  drawVehicle(ctx, frame.vehicle);
  drawEstimate(ctx, frame.estimate);
  drawScaleBar(ctx, height);
}

// ---------------------------------------------------------------- basemap (OSM raster tiles)

// The datum (WGS-84) places the local east/north plane on Web Mercator. Near the datum, one ground meter is
// 1/cos(latitude) Mercator meters. This stretch is almost constant over a few km.
function basemapAnchor(datum = state.course.datum) {
  if (!datum) return null;
  const [latitude, longitude] = datum;
  const lat = (latitude * Math.PI) / 180;
  return {
    x: MERCATOR_RADIUS * ((longitude * Math.PI) / 180),
    y: MERCATOR_RADIUS * Math.log(Math.tan(Math.PI / 4 + lat / 2)),
    metersPerGround: 1 / Math.cos(lat),// ground meters -> Mercator meters
  };
}

function mapToMercator(anchor, east, north) {
  return [anchor.x + east * anchor.metersPerGround, anchor.y + north * anchor.metersPerGround];
}

function mercatorToMap(anchor, mx, my) {
  return [(mx - anchor.x) / anchor.metersPerGround, (my - anchor.y) / anchor.metersPerGround];
}

// Choose the zoom whose native tile resolution is nearest to the on-screen meters per pixel at the datum.
function basemapZoom(anchor) {
  const level = Math.log2((2 * MERCATOR_EXTENT * state.camera.scale) / (TILE_SIZE * anchor.metersPerGround));
  return Math.max(0, Math.min(MAX_TILE_ZOOM, Math.round(level)));
}

function basemapTile(z, x, y) {
  const key = `${z}/${x}/${y}`;
  let image = state.basemap.tiles.get(key);
  if (!image) {
    image = new Image();
    image.src = `https://tile.openstreetmap.org/${z}/${x}/${y}.png`;
    state.basemap.tiles.set(key, image);
    if (state.basemap.tiles.size > MAX_TILE_CACHE) {
      state.basemap.tiles.delete(state.basemap.tiles.keys().next().value);
    }
  }
  return image;
}

function drawBasemap(ctx, width, height) {
  const anchor = state.basemap.enabled ? basemapAnchor() : null;
  if (!anchor) return;

  const zoom = basemapZoom(anchor);
  const worldSize = TILE_SIZE * 2 ** zoom;
  const toPixel = (east, north) => {
    const [mx, my] = mapToMercator(anchor, east, north);
    return [((mx + MERCATOR_EXTENT) / (2 * MERCATOR_EXTENT)) * worldSize,
      ((MERCATOR_EXTENT - my) / (2 * MERCATOR_EXTENT)) * worldSize];
  };

  const [left, top] = screenToWorld(0, 0);
  const [right, bottom] = screenToWorld(width, height);
  let minPx = Infinity, minPy = Infinity, maxPx = -Infinity, maxPy = -Infinity;
  for (const [east, north] of [[left, top], [right, top], [left, bottom], [right, bottom]]) {
    const [px, py] = toPixel(east, north);
    minPx = Math.min(minPx, px); maxPx = Math.max(maxPx, px);
    minPy = Math.min(minPy, py); maxPy = Math.max(maxPy, py);
  }

  const count = 2 ** zoom;
  const pixelToMap = (px, py) => mercatorToMap(anchor,
    (px / worldSize) * (2 * MERCATOR_EXTENT) - MERCATOR_EXTENT,
    MERCATOR_EXTENT - (py / worldSize) * (2 * MERCATOR_EXTENT));
  ctx.save();
  ctx.imageSmoothingEnabled = true;
  for (let ty = Math.floor(minPy / TILE_SIZE); ty <= Math.floor(maxPy / TILE_SIZE); ty++) {
    if (ty < 0 || ty >= count) continue;
    for (let tx = Math.floor(minPx / TILE_SIZE); tx <= Math.floor(maxPx / TILE_SIZE); tx++) {
      const image = basemapTile(zoom, ((tx % count) + count) % count, ty);
      if (!image.complete || image.naturalWidth === 0) continue;
      const [sx0, sy0] = worldToScreen(...pixelToMap(tx * TILE_SIZE, ty * TILE_SIZE));
      const [sx1, sy1] = worldToScreen(...pixelToMap((tx + 1) * TILE_SIZE, (ty + 1) * TILE_SIZE));
      const x = Math.floor(sx0), y = Math.floor(sy0);
      ctx.drawImage(image, x, y, Math.ceil(sx1) - x, Math.ceil(sy1) - y);// snap to whole pixels to avoid seams
    }
  }
  ctx.restore();
}

// ---------------------------------------------------------------- elevation (bake a DEM from Terrarium tiles)

// Mapzen/AWS "terrarium" elevation tiles use the same XYZ scheme as the basemap. terrariumHeight() decodes one tile
// pixel to meters above sea level. The code resamples the tiles into a map-XY grid and POSTs it.
const TERRARIUM_MAX_ZOOM = 15;
const ELEVATION_SPACING = 5;// [m] windows have their samples at multiples of it, so they agree where they overlap
const ELEVATION_WINDOW = { x0: -150, y0: -150, x1: 250, y1: 200 };// [m] around a new datum
const ELEVATION_MARGIN = 200;// [m] a window reaches this far past the route and the vehicle
const ELEVATION_CLEARANCE = 80;// [m] a window grows when the vehicle comes this near to its edge
const ELEVATION_LARGEST_SIDE = 10000;// [m]
const ELEVATION_RETRY = 10000;// [ms] after a load that failed

const terrariumHeight = (data, index) => data[index] * 256 + data[index + 1] + data[index + 2] / 256 - 32768;

function terrariumZoom(anchor, spacing) {
  const level = Math.log2((2 * MERCATOR_EXTENT) / (TILE_SIZE * spacing * anchor.metersPerGround));
  return Math.max(0, Math.min(TERRARIUM_MAX_ZOOM, Math.round(level)));
}

// Loads one tile and decodes it to RGBA bytes. Rejects when the canvas is tainted (the tile server blocks CORS).
function loadTerrariumTile(z, x, y) {
  return new Promise((resolve, reject) => {
    const image = new Image();
    image.crossOrigin = "anonymous";
    image.onload = () => {
      const canvas = document.createElement("canvas");
      canvas.width = canvas.height = TILE_SIZE;
      const context = canvas.getContext("2d", { willReadFrequently: true });
      context.drawImage(image, 0, 0);
      try {
        resolve(context.getImageData(0, 0, TILE_SIZE, TILE_SIZE).data);
      } catch {
        reject(new Error("elevation tiles blocked by CORS"));
      }
    };
    image.onerror = () => reject(new Error(`failed to load elevation tile ${z}/${x}/${y}`));
    image.src = `https://s3.amazonaws.com/elevation-tiles-prod/terrarium/${z}/${x}/${y}.png`;
  });
}

// The elevation of the ground in the window, as a grid for the server.
async function bakeElevation(anchor, { x0, y0, x1, y1 } = ELEVATION_WINDOW) {
  if (!anchor) throw new Error("no datum set");
  const spacing = ELEVATION_SPACING;
  const zoom = terrariumZoom(anchor, spacing);
  const worldSize = TILE_SIZE * 2 ** zoom;
  const toPixel = (east, north) => {
    const [mx, my] = mapToMercator(anchor, east, north);
    return [((mx + MERCATOR_EXTENT) / (2 * MERCATOR_EXTENT)) * worldSize,
      ((MERCATOR_EXTENT - my) / (2 * MERCATOR_EXTENT)) * worldSize];
  };

  let minPx = Infinity, minPy = Infinity, maxPx = -Infinity, maxPy = -Infinity;
  for (const [east, north] of [[x0, y0], [x1, y0], [x0, y1], [x1, y1]]) {
    const [px, py] = toPixel(east, north);
    minPx = Math.min(minPx, px); maxPx = Math.max(maxPx, px);
    minPy = Math.min(minPy, py); maxPy = Math.max(maxPy, py);
  }
  const count = 2 ** zoom;
  const clampTile = (value) => Math.max(0, Math.min(count - 1, value));
  const tiles = new Map();
  const jobs = [];
  for (let ty = clampTile(Math.floor((minPy - 1) / TILE_SIZE)); ty <= clampTile(Math.floor((maxPy + 1) / TILE_SIZE)); ty++) {
    for (let tx = clampTile(Math.floor((minPx - 1) / TILE_SIZE)); tx <= clampTile(Math.floor((maxPx + 1) / TILE_SIZE)); tx++) {
      jobs.push(loadTerrariumTile(zoom, tx, ty).then((data) => tiles.set(`${tx},${ty}`, data)));
    }
  }
  await Promise.all(jobs);

  const pixelElevation = (gx, gy) => {
    const cx = Math.min(Math.max(gx, 0), worldSize - 1), cy = Math.min(Math.max(gy, 0), worldSize - 1);
    const data = tiles.get(`${Math.floor(cx / TILE_SIZE)},${Math.floor(cy / TILE_SIZE)}`);
    if (!data) return 0;
    const lx = Math.floor(cx) % TILE_SIZE, ly = Math.floor(cy) % TILE_SIZE;
    return terrariumHeight(data, (ly * TILE_SIZE + lx) * 4);
  };
  const sample = (east, north) => {
    const [px, py] = toPixel(east, north);
    const gx = px - 0.5, gy = py - 0.5;// pixel centers sit at integer+0.5
    const x = Math.floor(gx), y = Math.floor(gy), tx = gx - x, ty = gy - y;
    const south = pixelElevation(x, y) * (1 - tx) + pixelElevation(x + 1, y) * tx;
    const north2 = pixelElevation(x, y + 1) * (1 - tx) + pixelElevation(x + 1, y + 1) * tx;
    return south * (1 - ty) + north2 * ty;
  };

  const columns = Math.round((x1 - x0) / spacing) + 1;
  const rows = Math.round((y1 - y0) / spacing) + 1;
  const heights = new Array(columns * rows);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < columns; c++) { heights[r * columns + c] = sample(x0 + c * spacing, y0 + r * spacing); }
  }
  return { origin_x: x0, origin_y: y0, spacing, columns, rows, heights };
}

// `window` grown to reach `margin` past each point.
function windowAround(points, window, margin) {
  const below = (value) => Math.floor((value - margin) / ELEVATION_SPACING) * ELEVATION_SPACING;
  const above = (value) => Math.ceil((value + margin) / ELEVATION_SPACING) * ELEVATION_SPACING;
  return points.reduce((grown, [x, y]) => ({
    x0: Math.min(grown.x0, below(x)), y0: Math.min(grown.y0, below(y)),
    x1: Math.max(grown.x1, above(x)), y1: Math.max(grown.y1, above(y)),
  }), window);
}

const reaches = (outer, inner) =>
  outer.x0 <= inner.x0 && outer.y0 <= inner.y0 && outer.x1 >= inner.x1 && outer.y1 >= inner.y1;

let elevationWork = Promise.resolve();

// Loads the elevation around the points (map frame) when the window does not reach `clearance` past them. The vehicle
// drives on meanwhile. Without real elevation on the map, there is nothing to extend.
function extendElevation(points, clearance = ELEVATION_CLEARANCE, margin = ELEVATION_MARGIN) {
  const work = elevationWork.then(async () => {
    const window = state.terrain.window;
    if (!window || reaches(window, windowAround(points, window, clearance))) return;
    const wider = windowAround(points, window, margin);
    if (Math.max(wider.x1 - wider.x0, wider.y1 - wider.y0) > ELEVATION_LARGEST_SIDE) {
      throw new Error(`the area is longer than ${ELEVATION_LARGEST_SIDE / 1000} km`);
    }
    const datum = String(state.course.datum);
    const grid = await bakeElevation(basemapAnchor(), wider);
    if (String(state.course.datum) !== datum) return;// the vehicle went to another place meanwhile
    await api("/api/elevation", { ...grid, extend: true });
    state.terrain.window = wider;
  });
  elevationWork = work.catch(() => {});
  return work;
}

const follower = { busy: false, retryAt: 0 };

// Keeps the real elevation ahead of the vehicle.
function followWithElevation(vehicle) {
  const window = state.terrain.window;
  if (!window || follower.busy || performance.now() < follower.retryAt) return;
  const here = [[vehicle.x, vehicle.y]];
  if (reaches(window, windowAround(here, window, ELEVATION_CLEARANCE))) return;
  follower.busy = true;
  extendElevation(here).catch((error) => {
    console.warn(`no elevation ahead of the vehicle: ${error.message}`);
    follower.retryAt = performance.now() + ELEVATION_RETRY;
  }).finally(() => { follower.busy = false; });
}

// The points of a route request, in the map frame.
function routePoints({ frame, points }) {
  const anchor = basemapAnchor();
  const places = points.map((item) => item.point || item);
  if (frame !== "wgs84" || !anchor) return places;
  return places.map(([latitude, longitude]) => {
    const place = basemapAnchor([latitude, longitude]);
    return mercatorToMap(anchor, place.x, place.y);
  });
}

// ---------------------------------------------------------------- terrain

async function refreshTerrain(version) {
  state.terrain.version = version;
  try {
    const grid = await api("/api/terrain");
    const [x0, y0, x1, y1] = grid.elevation_window || [];
    state.terrain.window = grid.elevation_window ? { x0, y0, x1, y1 } : null;
    $("btn-elevation-clear").hidden = !grid.elevation_window;
    buildTerrain(grid);
  } catch (error) {
    console.error(error);
  }
}

// Neutral-gray shaded relief (lit from the north-west) and contour lines, so the terrain stays behind the data colors.
function buildTerrain(grid) {
  const flat = grid.max - grid.min < 0.05;
  $("terrain-legend").hidden = flat;
  state.terrain.grid = grid;
  if (flat) { state.terrain.image = null; state.terrain.contours = null; return; }

  const { columns, rows, heights, spacing } = grid;
  const at = (c, r) => heights[Math.min(rows - 1, Math.max(0, r)) * columns + Math.min(columns - 1, Math.max(0, c))];
  const canvas = document.createElement("canvas");
  canvas.width = columns;
  canvas.height = rows;
  const context = canvas.getContext("2d");
  const pixels = context.createImageData(columns, rows);
  const light = [-Math.SQRT1_2 * 0.6, Math.SQRT1_2 * 0.6, 0.8];
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < columns; c++) {
      const dx = (at(c + 1, r) - at(c - 1, r)) / (2 * spacing);
      const dy = (at(c, r + 1) - at(c, r - 1)) / (2 * spacing);
      const norm = Math.hypot(dx, dy, 1);
      const shade = (-dx * light[0] - dy * light[1] + light[2]) / norm;
      const elevation = (at(c, r) - grid.min) / (grid.max - grid.min);
      const gray = Math.max(0, Math.min(255, 14 + 34 * elevation + 40 * (shade - 0.8)));
      const index = ((rows - 1 - r) * columns + c) * 4;// image rows run north to south
      pixels.data[index] = pixels.data[index + 1] = pixels.data[index + 2] = gray;
      pixels.data[index + 3] = 255;
    }
  }
  context.putImageData(pixels, 0, 0);
  state.terrain.image = canvas;
  state.terrain.interval = contourInterval(grid.max - grid.min);
  state.terrain.contours = contourPath(grid, state.terrain.interval);
  $("contour-interval").textContent = `${state.terrain.interval} m`;
}

function contourInterval(range) {
  return [0.25, 0.5, 1, 2, 5, 10].find((step) => range / step <= 16) || 20;
}

// Marching squares over the height grid, in world coordinates.
function contourPath(grid, interval) {
  const { columns, rows, heights, spacing, bounds } = grid;
  const path = new Path2D();
  const x = (c) => bounds[0] + c * spacing;
  const y = (r) => bounds[1] + r * spacing;
  const height = (c, r) => heights[r * columns + c];
  const first = Math.ceil(grid.min / interval) * interval;
  for (let level = first; level <= grid.max; level += interval) {
    for (let r = 0; r < rows - 1; r++) {
      for (let c = 0; c < columns - 1; c++) {
        const corners = [[c, r], [c + 1, r], [c + 1, r + 1], [c, r + 1]];
        const crossings = [];
        for (let edge = 0; edge < 4; edge++) {
          const [ca, ra] = corners[edge], [cb, rb] = corners[(edge + 1) % 4];
          const ha = height(ca, ra), hb = height(cb, rb);
          if ((ha < level) === (hb < level)) continue;
          const t = (level - ha) / (hb - ha);
          crossings.push([x(ca) + t * (x(cb) - x(ca)), y(ra) + t * (y(rb) - y(ra))]);
        }
        for (let i = 0; i + 1 < crossings.length; i += 2) {
          path.moveTo(...crossings[i]);
          path.lineTo(...crossings[i + 1]);
        }
      }
    }
  }
  return path;
}

function drawGridImage(ctx, image, grid) {
  const [left, top] = worldToScreen(grid.bounds[0] - grid.spacing / 2, grid.bounds[3] + grid.spacing / 2);
  const size = grid.spacing * state.camera.scale;
  ctx.save();
  ctx.imageSmoothingEnabled = true;
  ctx.drawImage(image, left, top, image.width * size, image.height * size);
  ctx.restore();
}

function drawTerrain(ctx) {
  const { image, contours, grid } = state.terrain;
  if (!image) return;

  // The relief is opaque dark gray for the dark background. Over the basemap it is translucent, so the map shows
  // through as shaded terrain.
  ctx.save();
  if (state.basemap.enabled) ctx.globalAlpha = 0.5;
  drawGridImage(ctx, image, grid);
  ctx.restore();

  const scale = state.camera.scale;
  const [originX, originY] = worldToScreen(0, 0);
  const ratio = window.devicePixelRatio || 1;
  ctx.save();
  ctx.setTransform(ratio * scale, 0, 0, -ratio * scale, ratio * originX, ratio * originY);
  // Light contours suit the dark background. Over the bright basemap they are dark.
  ctx.strokeStyle = state.basemap.enabled ? "rgba(20, 20, 20, 0.4)" : "rgba(217, 217, 217, 0.16)";
  ctx.lineWidth = 1 / scale;
  ctx.stroke(contours);
  ctx.restore();
}

async function refreshCostmap(version) {
  state.costmap.version = version;
  try {
    Object.assign(state.costmap, buildCostImage(await api("/api/costmap")));
  } catch (error) {
    console.error(error);
  }
}

const LOCAL_MAP_INTERVAL = 500;

async function refreshLocalCostmap() {
  const layer = state.localCostmap;
  const now = performance.now();
  if (layer.loading || now - layer.last < LOCAL_MAP_INTERVAL) return;
  layer.loading = true;
  layer.last = now;
  try {
    const message = await api("/api/local_costmap");
    layer.version = message.version;
    Object.assign(layer, buildCostImage(message));
  } catch (error) {
    console.error(error);
  } finally {
    layer.loading = false;
  }
}

// nav2 values: 0-252 graded, 253 inscribed, 254 lethal, 255 unknown.
const COST_INSCRIBED = 253;
const COST_LETHAL = 254;
const COST_UNKNOWN = 255;

// The color of a cell as [red, green, blue, alpha 0-255]. Graded cost goes from clear (free) through yellow to red.
// The alpha follows the square root of the cost, so moderate cost shows clearly and flat open ground stays faint.
function costColor(value) {
  if (value === COST_UNKNOWN) return [128, 128, 128, 90];
  if (value === COST_LETHAL) return [170, 20, 170, 220];
  if (value === COST_INSCRIBED) return [110, 10, 10, 190];
  if (value === 0) return [0, 0, 0, 0];
  const t = value / 252;
  return [235, Math.round(210 * (1 - t)), 40, Math.round(190 * Math.sqrt(t))];
}

// One pixel for each cell, as { image, grid }. The image is drawn without smoothing, so each cell keeps its own color.
function buildCostImage(message) {
  if (!message.values) return { image: null, grid: null };
  const { columns, rows, values, resolution, origin_x: originX, origin_y: originY, frame } = message;
  const canvas = document.createElement("canvas");
  canvas.width = columns;
  canvas.height = rows;
  const context = canvas.getContext("2d");
  const pixels = context.createImageData(columns, rows);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < columns; c++) {
      const index = ((rows - 1 - r) * columns + c) * 4;// image rows run north to south
      pixels.data.set(costColor(values[r * columns + c]), index);
    }
  }
  context.putImageData(pixels, 0, 0);
  return { image: canvas, grid: { left: originX, top: originY + rows * resolution, resolution, frame } };
}

// Draws a cost layer, whose grid lies at `frame` (x, y, yaw) in the map. With `outlined`, a dashed edge shows where the
// map ends.
function drawCostLayer(ctx, layer, outlined = false) {
  const { enabled, image, grid } = layer;
  if (!enabled || !image) return;
  const { scale } = state.camera;
  const [frameX, frameY, frameYaw] = grid.frame;
  const [left, top] = [grid.left * scale, -grid.top * scale];
  const size = grid.resolution * scale;
  ctx.save();
  ctx.translate(...worldToScreen(frameX, frameY));
  ctx.rotate(-frameYaw);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(image, left, top, image.width * size, image.height * size);
  if (outlined) {
    ctx.strokeStyle = "rgba(170, 20, 170, 0.8)";
    ctx.setLineDash([6, 4]);
    ctx.lineWidth = 1.5;
    ctx.strokeRect(left, top, image.width * size, image.height * size);
  }
  ctx.restore();
}

function updateCostLegend() {
  $("costmap-legend").hidden = !state.costmap.enabled && !state.localCostmap.enabled;
}

function setLocalCostmapVisible(visible) {
  state.localCostmap.enabled = visible;
  $("local-costmap-toggle").checked = visible;
  updateCostLegend();
  if (visible) refreshLocalCostmap();
}

function setCostmapVisible(visible) {
  state.costmap.enabled = visible;
  $("costmap-toggle").checked = visible;
  updateCostLegend();
  if (visible && state.frame && state.frame.costmap_version !== state.costmap.version) {
    refreshCostmap(state.frame.costmap_version);
  }
}

// Tints slick ground blue and sticky (muddy) ground orange, from grip < 1 and rolling resistance > 1.
function drawSurface(ctx) {
  const { image, grid } = state.surface;
  if (image) drawGridImage(ctx, image, grid);
}

async function refreshSurface(version) {
  state.surface.version = version;
  try {
    buildSurface(await api("/api/surface"));
  } catch (error) {
    console.error(error);
  }
}

function buildSurface(grid) {
  const uniform = grid.min > 0.999 && grid.max_drag < 1.001;
  $("surface-legend").hidden = uniform;
  state.surface.grid = grid;
  if (uniform) { state.surface.image = null; return; }

  const { columns, rows, grip, drag } = grid;
  const canvas = document.createElement("canvas");
  canvas.width = columns;
  canvas.height = rows;
  const context = canvas.getContext("2d");
  const pixels = context.createImageData(columns, rows);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < columns; c++) {
      const i = r * columns + c;
      const slick = Math.max(0, 1 - grip[i]);// 0 (full grip) .. ~0.9 (ice)
      const sticky = Math.min(1, Math.max(0, (drag[i] - 1) / 5));// 0 .. 1 (mud)
      const index = ((rows - 1 - r) * columns + c) * 4;// image rows run north to south
      // Blue for slick, orange for sticky. Alpha increases with severity.
      pixels.data[index] = Math.round(51 + sticky * 180);
      pixels.data[index + 1] = Math.round(140 - slick * 40 - sticky * 38);
      pixels.data[index + 2] = Math.round(237 * slick + 36 * sticky);
      pixels.data[index + 3] = Math.round(150 * Math.max(slick, sticky));
    }
  }
  context.putImageData(pixels, 0, 0);
  state.surface.image = canvas;
}

// Dark-gray lines suit the dark background. Over the light basemap they change to translucent black, so the grid is
// legible on both.
function gridColors() {
  if (!state.basemap.enabled) return { minor: COLORS.grid, major: COLORS.gridMajor };
  return { minor: "rgba(0, 0, 0, 0.22)", major: "rgba(0, 0, 0, 0.38)" };
}

function drawGrid(ctx, width, height) {
  const [x0, y1] = screenToWorld(0, 0);
  const [x1, y0] = screenToWorld(width, height);
  const minor = state.camera.scale > 4 ? 5 : 10;
  const major = minor * 5;
  const colors = gridColors();
  ctx.lineWidth = 1;
  for (let x = Math.floor(x0 / minor) * minor; x <= x1; x += minor) {
    ctx.strokeStyle = Math.abs(x % major) < 1e-6 ? colors.major : colors.minor;
    const [px] = worldToScreen(x, 0);
    ctx.beginPath(); ctx.moveTo(Math.round(px) + 0.5, 0); ctx.lineTo(Math.round(px) + 0.5, height); ctx.stroke();
  }
  for (let y = Math.floor(y0 / minor) * minor; y <= y1; y += minor) {
    ctx.strokeStyle = Math.abs(y % major) < 1e-6 ? colors.major : colors.minor;
    const [, py] = worldToScreen(0, y);
    ctx.beginPath(); ctx.moveTo(0, Math.round(py) + 0.5); ctx.lineTo(width, Math.round(py) + 0.5); ctx.stroke();
  }
}

function speedColor(speed, maxSpeed) {
  const fraction = Math.max(0, Math.min(1, speed / Math.max(maxSpeed, 0.1)));
  return SPEED_RAMP[Math.round(fraction * (SPEED_RAMP.length - 1))];
}

// The corridor in which the vehicle can go beside a path, onto cheaper ground: `halfWidth` meters to each side.
function drawCorridor(ctx, path, halfWidth) {
  if (!(halfWidth > 0)) return;
  ctx.save();
  ctx.globalAlpha = 0.16;
  ctx.strokeStyle = COLORS.corridor;
  ctx.lineWidth = 2 * halfWidth * state.camera.scale;
  ctx.lineCap = "butt";
  ctx.lineJoin = "round";
  strokePoints(ctx, path);
  ctx.restore();
}

// The path that the vehicle follows beside its route, on cheaper ground.
function drawShiftedPath(ctx, path) {
  if (!path) return;
  ctx.save();
  ctx.strokeStyle = COLORS.corridor;
  ctx.lineWidth = 3;
  strokePoints(ctx, path);
  ctx.restore();
}

function strokePoints(ctx, points) {
  ctx.beginPath();
  points.forEach(([x, y], i) => {
    const [px, py] = worldToScreen(x, y);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  });
  ctx.stroke();
}

function drawCourse(ctx) {
  const course = state.course;
  const frame = state.frame;
  if (!course.path || !frame || frame.mode !== "waypoints") return;
  drawCorridor(ctx, course.path, frame.guidance.shift.corridor);

  const maxSpeed = Math.max(...course.path.map((p) => p[2]));
  ctx.lineWidth = 4;
  ctx.lineCap = "round";
  for (let i = 1; i < course.path.length; i++) {
    const [ax, ay] = worldToScreen(course.path[i - 1][0], course.path[i - 1][1]);
    const [bx, by] = worldToScreen(course.path[i][0], course.path[i][1]);
    ctx.strokeStyle = speedColor(course.path[i][2], maxSpeed);
    ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
  }

  drawShiftedPath(ctx, frame.guidance.shift.path);

  const mission = frame.mission;
  const lastResult = new Map();
  for (const record of mission.history || []) lastResult.set(record.index, record.ok);
  const tolerance = mission.tolerance || 1;
  const kinds = course.kinds || [];
  let drawnIndex = -1;
  course.waypoints.forEach(([x, y], index) => {
    if (kinds[index] === "searched") return;
    drawnIndex += 1;
    const [px, py] = worldToScreen(x, y);
    const isNext = !mission.completed && mission.next === index;
    if (kinds[index] === "suggested") {
      drawSuggestedMarker(ctx, px, py, isNext ? COLORS.textPrimary : COLORS.textSecondary);
      return;
    }
    ctx.setLineDash([4, 4]);
    ctx.lineWidth = isNext ? 2 : 1.5;
    ctx.strokeStyle = isNext ? COLORS.textPrimary : COLORS.textSecondary;
    ctx.beginPath(); ctx.arc(px, py, Math.max(tolerance * state.camera.scale, 5), 0, 2 * Math.PI); ctx.stroke();
    ctx.setLineDash([]);

    const result = lastResult.get(index);
    ctx.fillStyle = result === undefined ? COLORS.textSecondary : result ? COLORS.good : COLORS.critical;
    ctx.beginPath(); ctx.arc(px, py, 4, 0, 2 * Math.PI); ctx.fill();
    ctx.fillStyle = COLORS.textPrimary;
    ctx.font = "12px system-ui, sans-serif";
    ctx.textAlign = "left";
    ctx.textBaseline = "bottom";
    const mark = result === undefined ? "" : result ? " ✓" : " ✗";
    ctx.fillText(`${drawnIndex}${mark}`, px + 7, py - 5);
  });
}

function drawSuggestedMarker(ctx, px, py, stroke) {
  ctx.setLineDash([]);
  ctx.lineWidth = 1.5;
  ctx.strokeStyle = stroke;
  ctx.beginPath(); ctx.arc(px, py, 3.5, 0, 2 * Math.PI); ctx.stroke();
}

// The route that waits for approval: the operator's route as drawn (faint), the course as a dashed line shaded by
// planned speed, its waypoints, and the impasse if any. Searched waypoints have no marker.
function drawPending(ctx) {
  const preview = state.pending.preview;
  if (!preview) return;
  if (preview.shaped.length > 0) drawAsDrawn(ctx, preview.drawn, preview.closed);
  drawCorridor(ctx, preview.path, preview.corridor);
  const maxSpeed = Math.max(...preview.path.map((p) => p[2]));
  ctx.lineWidth = 3;
  ctx.setLineDash([8, 6]);
  for (let i = 1; i < preview.path.length; i++) {
    const [ax, ay] = worldToScreen(preview.path[i - 1][0], preview.path[i - 1][1]);
    const [bx, by] = worldToScreen(preview.path[i][0], preview.path[i][1]);
    ctx.strokeStyle = speedColor(preview.path[i][2], maxSpeed);
    ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
  }
  ctx.setLineDash([]);
  preview.waypoints.forEach(([x, y], index) => {
    if (preview.kinds[index] === "searched") return;
    const [px, py] = worldToScreen(x, y);
    if (preview.kinds[index] === "suggested") {
      drawSuggestedMarker(ctx, px, py, COLORS.warning);
    } else {
      ctx.fillStyle = COLORS.warning;
      ctx.beginPath(); ctx.arc(px, py, 4, 0, 2 * Math.PI); ctx.fill();
    }
  });
  const impasse = preview.verdict.impasse;
  if (impasse) {
    const [px, py] = worldToScreen(impasse.x, impasse.y);
    ctx.strokeStyle = COLORS.critical;
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(px - 7, py - 7); ctx.lineTo(px + 7, py + 7);
    ctx.moveTo(px + 7, py - 7); ctx.lineTo(px - 7, py + 7);
    ctx.stroke();
  }
}

// The operator's route as drawn, as a thin faint line, under a course that route search changed.
function drawAsDrawn(ctx, points, closed) {
  if (points.length < 2) return;
  ctx.save();
  ctx.globalAlpha = 0.45;
  ctx.strokeStyle = COLORS.textSecondary;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([3, 5]);
  ctx.beginPath();
  points.forEach(([x, y], i) => {
    const [px, py] = worldToScreen(x, y);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  });
  if (closed && points.length > 2) ctx.closePath();
  ctx.stroke();
  ctx.restore();
}

function drawDraft(ctx) {
  if (!state.editing || state.draft.length === 0) return;
  ctx.strokeStyle = COLORS.warning;
  ctx.fillStyle = COLORS.warning;
  ctx.lineWidth = 1.5;
  ctx.setLineDash([6, 4]);
  ctx.beginPath();
  state.draft.forEach(([x, y], i) => {
    const [px, py] = worldToScreen(x, y);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  });
  if ($("edit-closed").checked && state.draft.length > 2) {
    const [px, py] = worldToScreen(...state.draft[0]);
    ctx.lineTo(px, py);
  }
  ctx.stroke();
  ctx.setLineDash([]);
  state.draft.forEach(([x, y, kind], i) => {
    const [px, py] = worldToScreen(x, y);
    if (kind === "suggested") {
      drawSuggestedMarker(ctx, px, py, COLORS.warning);
    } else {
      ctx.beginPath(); ctx.arc(px, py, 5, 0, 2 * Math.PI); ctx.fill();
    }
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillText(String(i), px + 7, py - 7);
  });
}

function drawTrail(ctx) {
  if (state.trail.length < 2) return;
  ctx.strokeStyle = COLORS.series1;
  ctx.globalAlpha = 0.7;
  ctx.lineWidth = 2;
  ctx.beginPath();
  state.trail.forEach(({ x, y }, i) => {
    const [px, py] = worldToScreen(x, y);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  });
  ctx.stroke();
  ctx.globalAlpha = 1;
}

function drawHorizon(ctx, frame) {
  if (frame.target.track_position) {
    ctx.fillStyle = COLORS.series2;
    for (const [x, y] of frame.reference) {
      const [px, py] = worldToScreen(x, y);
      ctx.beginPath(); ctx.arc(px, py, 2.5, 0, 2 * Math.PI); ctx.fill();
    }
  }
  ctx.strokeStyle = COLORS.series3;
  ctx.lineWidth = 2;
  ctx.beginPath();
  frame.predicted.forEach(([x, y], i) => {
    const [px, py] = worldToScreen(x, y);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  });
  ctx.stroke();
  ctx.fillStyle = COLORS.series3;
  const [ex, ey] = frame.predicted.length ? worldToScreen(...frame.predicted[frame.predicted.length - 1]) : [0, 0];
  if (frame.predicted.length) { ctx.beginPath(); ctx.arc(ex, ey, 4, 0, 2 * Math.PI); ctx.fill(); }
}

function drawHeadingCommand(ctx, frame) {
  const { x, y } = frame.vehicle;
  const heading = frame.heading_command.heading;
  const length = 8 + frame.heading_command.speed;
  const [ax, ay] = worldToScreen(x, y);
  const [bx, by] = worldToScreen(x + length * Math.cos(heading), y + length * Math.sin(heading));
  ctx.strokeStyle = COLORS.series2;
  ctx.fillStyle = COLORS.series2;
  ctx.lineWidth = 2;
  ctx.setLineDash([6, 4]);
  ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
  ctx.setLineDash([]);
  const angle = Math.atan2(by - ay, bx - ax);
  ctx.beginPath();
  ctx.moveTo(bx, by);
  ctx.lineTo(bx - 10 * Math.cos(angle - 0.4), by - 10 * Math.sin(angle - 0.4));
  ctx.lineTo(bx - 10 * Math.cos(angle + 0.4), by - 10 * Math.sin(angle + 0.4));
  ctx.closePath(); ctx.fill();
  ctx.font = "12px system-ui, sans-serif";
  ctx.textAlign = "left";
  ctx.fillText(`commanded ${normalizeDegrees(heading * DEG).toFixed(0)}° @ ${frame.heading_command.speed.toFixed(1)} m/s`, bx + 8, by);
}

function drawVehicle(ctx, vehicle) {
  if (vehicle.kind === "skid_steer") drawSkidSteer(ctx, vehicle);
  else drawAckermann(ctx, vehicle);
}

// Where the control side thinks the vehicle is: a cross at the estimate, and the ellipse of two standard deviations.
function drawEstimate(ctx, estimate) {
  if (!estimate || estimate.position_source === "ground_truth") return;
  const [xx, xy, yy] = estimate.position_covariance;
  const mean = (xx + yy) / 2;
  const spread = Math.hypot((xx - yy) / 2, xy);
  const angle = 0.5 * Math.atan2(2 * xy, xx - yy);
  const major = 2 * Math.sqrt(mean + spread);
  const minor = 2 * Math.sqrt(Math.max(0, mean - spread));
  const [cx, cy] = worldToScreen(estimate.x, estimate.y);
  const [ex, ey] = worldToScreen(estimate.x + 1, estimate.y);
  const pixelsPerMeter = Math.hypot(ex - cx, ey - cy);
  const lost = estimate.position_status !== "aligned";
  ctx.strokeStyle = lost ? COLORS.warning : COLORS.series2;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(cx - 5, cy); ctx.lineTo(cx + 5, cy);
  ctx.moveTo(cx, cy - 5); ctx.lineTo(cx, cy + 5);
  ctx.stroke();
  if (major * pixelsPerMeter < 3) return;
  // The y axis of the screen points down.
  ctx.beginPath();
  ctx.ellipse(cx, cy, major * pixelsPerMeter, minor * pixelsPerMeter, -angle, 0, 2 * Math.PI);
  ctx.stroke();
}

function drawPolygon(ctx, corners, toScreen) {
  ctx.beginPath();
  corners.forEach(([lx, ly], i) => { const [px, py] = toScreen(lx, ly); if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
  ctx.closePath();
}

function bodyFrame(vehicle) {
  const cos = Math.cos(vehicle.yaw), sin = Math.sin(vehicle.yaw);
  return (lx, ly) => worldToScreen(vehicle.x + lx * cos - ly * sin, vehicle.y + lx * sin + ly * cos);
}

// Body centered on the reference point, two sides, and an arrow for each side that shows its speed.
function drawSkidSteer(ctx, vehicle) {
  const toScreen = bodyFrame(vehicle);
  const halfLength = 1.1, halfTrack = vehicle.track_width / 2, wheelWidth = 0.3;
  ctx.fillStyle = "rgba(217,217,217,0.18)";
  ctx.strokeStyle = COLORS.vehicle;
  ctx.lineWidth = 1.5;
  drawPolygon(ctx, [[-halfLength, -halfTrack], [halfLength, -halfTrack], [halfLength, halfTrack], [-halfLength, halfTrack]], toScreen);
  ctx.fill(); ctx.stroke();

  ctx.fillStyle = COLORS.vehicle;
  for (const side of [-1, 1]) {
    const y0 = side * halfTrack - wheelWidth / 2, y1 = side * halfTrack + wheelWidth / 2;
    drawPolygon(ctx, [[-halfLength - 0.1, y0], [halfLength + 0.1, y0], [halfLength + 0.1, y1], [-halfLength - 0.1, y1]], toScreen);
    ctx.fill();
  }

  const scale = 1.2 / Math.max(vehicle.max_side_speed, 0.1);
  ctx.strokeStyle = COLORS.series3;
  ctx.fillStyle = COLORS.series3;
  ctx.lineWidth = 2.5;
  for (const [side, speed] of [[1, vehicle.left_side], [-1, vehicle.right_side]]) {
    const y = side * (halfTrack + wheelWidth / 2 + 0.25);
    const length = speed * scale * 2;
    if (Math.abs(length) < 0.05) continue;
    const [ax, ay] = toScreen(-length / 2, y);
    const [bx, by] = toScreen(length / 2, y);
    ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.stroke();
    const angle = Math.atan2(by - ay, bx - ax);
    ctx.beginPath();
    ctx.moveTo(bx, by);
    ctx.lineTo(bx - 7 * Math.cos(angle - 0.5), by - 7 * Math.sin(angle - 0.5));
    ctx.lineTo(bx - 7 * Math.cos(angle + 0.5), by - 7 * Math.sin(angle + 0.5));
    ctx.closePath(); ctx.fill();
  }

  const [cx, cy] = toScreen(0, 0);
  ctx.fillStyle = COLORS.series1;
  ctx.beginPath(); ctx.arc(cx, cy, 3, 0, 2 * Math.PI); ctx.fill();
}

// Body outline relative to the rear axle (the reference point of the model), with steered front wheels.
function drawAckermann(ctx, vehicle) {
  const wheelbase = vehicle.wheelbase;
  const steering = vehicle.turn / DEG;
  const halfWidth = 0.95, rearOverhang = 0.9, frontOverhang = 0.9, halfTrack = 0.8;
  const wheelLength = 0.7, wheelWidth = 0.28;
  const toScreen = bodyFrame(vehicle);

  const body = [[-rearOverhang, -halfWidth], [wheelbase + frontOverhang, -halfWidth],
    [wheelbase + frontOverhang, halfWidth], [-rearOverhang, halfWidth]];
  ctx.fillStyle = "rgba(217,217,217,0.18)";
  ctx.strokeStyle = COLORS.vehicle;
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  body.forEach(([lx, ly], i) => { const [px, py] = toScreen(lx, ly); if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py); });
  ctx.closePath(); ctx.fill(); ctx.stroke();

  const wheel = (cx, cy, angle) => {
    const c = Math.cos(angle), s = Math.sin(angle);
    const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([u, v]) => {
      const lx = (u * wheelLength) / 2, ly = (v * wheelWidth) / 2;
      return toScreen(cx + lx * c - ly * s, cy + lx * s + ly * c);
    });
    ctx.fillStyle = COLORS.vehicle;
    ctx.beginPath();
    corners.forEach(([px, py], i) => (i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py)));
    ctx.closePath(); ctx.fill();
  };
  wheel(0, -halfTrack, 0);
  wheel(0, halfTrack, 0);
  wheel(wheelbase, -halfTrack, steering);
  wheel(wheelbase, halfTrack, steering);

  const [rx, ry] = toScreen(0, 0);
  ctx.fillStyle = COLORS.series1;
  ctx.beginPath(); ctx.arc(rx, ry, 3, 0, 2 * Math.PI); ctx.fill();
}

function drawScaleBar(ctx, height) {
  const meters = state.camera.scale > 8 ? 5 : state.camera.scale > 3 ? 10 : 25;
  const px = meters * state.camera.scale;
  ctx.strokeStyle = COLORS.textSecondary;
  ctx.fillStyle = COLORS.textSecondary;
  ctx.lineWidth = 2;
  const left = world.clientWidth - px - 16, y = height - 44;
  ctx.beginPath(); ctx.moveTo(left, y); ctx.lineTo(left + px, y); ctx.stroke();
  ctx.font = "11px system-ui, sans-serif";
  ctx.textAlign = "center";
  ctx.textBaseline = "bottom";
  ctx.fillText(`${meters} m`, left + px / 2, y - 3);
}

// ---------------------------------------------------------------- charts

const hover = { fraction: null };
const charts = [
  { title: "Speed", unit: "m/s", digits: 2, minSpan: 1, includeZero: true, series: [
    { label: "actual", color: COLORS.series1, value: (s) => s.speed },
    { label: "target", color: COLORS.series2, value: (s) => s.targetSpeed, dash: true },
  ] },
  { title: "Turn", unit: "", digits: 2, minSpan: 4, includeZero: true, series: [
    { label: "actual", color: COLORS.series1, value: (s) => s.turn },
    { label: "command", color: COLORS.series3, value: (s) => s.turnCommand },
  ], limits: (s) => [s.turnLimit, -s.turnLimit], limitLabel: "±limit" },
  { title: "Drive acceleration", unit: "m/s²", digits: 2, minSpan: 1, includeZero: true, series: [
    { label: "actual", color: COLORS.series1, value: (s) => s.acceleration },
    { label: "command", color: COLORS.series3, value: (s) => s.accelerationCommand },
  ], limits: (s) => [s.accelerationLimit, s.decelerationLimit], limitLabel: "limits" },
  { title: "Lateral (cross-track) error", unit: "m", digits: 3, minSpan: 0.2, includeZero: true, series: [
    { label: "lateral", color: COLORS.series1, value: (s) => s.lateral },
  ] },
  { title: "Heading error", unit: "deg", digits: 2, minSpan: 2, includeZero: true, series: [
    { label: "heading", color: COLORS.series1, value: (s) => s.heading },
  ] },
  { title: "QP solve time", unit: "ms", digits: 3, minSpan: 0.5, includeZero: true, series: [
    { label: "QP solve", color: COLORS.series1, value: (s) => s.solveMs },
  ] },
  { title: "Elevation", unit: "m", digits: 2, minSpan: 1, series: [
    { label: "vehicle", color: COLORS.series1, value: (s) => s.elevation },
  ] },
  { title: "Grade along heading", unit: "%", digits: 1, minSpan: 4, includeZero: true, series: [
    { label: "grade", color: COLORS.series1, value: (s) => s.grade },
  ] },
].map((spec) => new StripChart($("charts"), spec, hover));
const turnChart = charts[1];

// ---------------------------------------------------------------- render loop

function render() {
  drawWorld();
  for (const chart of charts) chart.draw(state.samples, CHART_WINDOW_SECONDS, COLORS);
  requestAnimationFrame(render);
}

// ---------------------------------------------------------------- world interaction

let drag = null;
world.addEventListener("mousedown", (event) => {
  if (event.button !== 0) return;
  const rect = world.getBoundingClientRect();
  if (zones.editing()) event.preventDefault();// the name field keeps the focus
  const corner = zones.grab(event.clientX - rect.left, event.clientY - rect.top);
  drag = { x: event.clientX, y: event.clientY, moved: false, corner };
});
window.addEventListener("mousemove", (event) => {
  if (!drag) return;
  if (drag.corner) {
    const rect = world.getBoundingClientRect();
    zones.moveTo(...screenToWorld(event.clientX - rect.left, event.clientY - rect.top));
    return;
  }
  const dx = event.clientX - drag.x, dy = event.clientY - drag.y;
  if (Math.abs(dx) + Math.abs(dy) > 3) {
    drag.moved = true;
    setFollow(false);
  }
  if (drag.moved) {
    state.camera.x -= dx / state.camera.scale;
    state.camera.y += dy / state.camera.scale;
    drag.x = event.clientX; drag.y = event.clientY;
  }
});
window.addEventListener("mouseup", (event) => {
  if (drag && !drag.moved && !drag.corner && event.target === world && (state.editing || zones.editing())) {
    const rect = world.getBoundingClientRect();
    const px = event.clientX - rect.left, py = event.clientY - rect.top;
    const [x, y] = screenToWorld(px, py);
    if (zones.editing()) zones.click(px, py, x, y);
    else if (event.shiftKey) toggleNearestKind(x, y);
    else state.draft.push([x, y, "required"]);
  }
  zones.drop();
  drag = null;
});
world.addEventListener("contextmenu", (event) => {
  event.preventDefault();
  const rect = world.getBoundingClientRect();
  if (zones.editing()) zones.undo(event.clientX - rect.left, event.clientY - rect.top);
  else if (state.editing) state.draft.pop();
});
world.addEventListener("wheel", (event) => {
  event.preventDefault();
  const rect = world.getBoundingClientRect();
  const [wx, wy] = screenToWorld(event.clientX - rect.left, event.clientY - rect.top);
  const factor = Math.exp(-event.deltaY * 0.0015);
  state.camera.scale = Math.max(0.5, Math.min(60, state.camera.scale * factor));
  if (!state.follow) {
    const [nx, ny] = screenToWorld(event.clientX - rect.left, event.clientY - rect.top);
    state.camera.x += wx - nx;
    state.camera.y += wy - ny;
  }
}, { passive: false });

function setFollow(follow) {
  state.follow = follow;
  $("follow").checked = follow;
}
$("follow").addEventListener("change", (event) => setFollow(event.target.checked));

function setHudVisible(visible) {
  $("hud").hidden = !visible;
  $("hud-toggle").checked = visible;
  if (visible && state.frame) hud.update(state.frame);
}
$("hud-toggle").addEventListener("change", (event) => setHudVisible(event.target.checked));

$("costmap-toggle").addEventListener("change", (event) => setCostmapVisible(event.target.checked));
$("local-costmap-toggle").addEventListener("change", (event) => setLocalCostmapVisible(event.target.checked));

$("basemap").checked = state.basemap.enabled;
$("basemap").addEventListener("change", (event) => {
  state.basemap.enabled = event.target.checked;
  $("basemap-attribution").hidden = !event.target.checked;
});

$("btn-elevation").addEventListener("click", async () => {
  const button = $("btn-elevation");
  const label = button.textContent;
  button.disabled = true;
  button.textContent = "Loading…";
  try {
    const places = [...(state.course.waypoints || []), [state.frame.vehicle.x, state.frame.vehicle.y]];
    await api("/api/elevation",
      await bakeElevation(basemapAnchor(), windowAround(places, ELEVATION_WINDOW, ELEVATION_CLEARANCE)));
    state.trail = [];
  } catch (error) {
    alert(`Elevation load failed: ${error.message}`);
  } finally {
    button.disabled = false;
    button.textContent = label;
  }
});
$("btn-elevation-clear").addEventListener("click", async () => {
  try {
    await api("/api/elevation", { clear: true });
  } catch (error) {
    alert(error.message);
  }
});

// ---------------------------------------------------------------- teleport

const MAX_MAP_LATITUDE = 85;// [deg] the basemap and the elevation tiles end here

// "latitude, longitude" in decimal degrees, as a map site gives it.
function parsePosition(text) {
  const tokens = text.replace(/[()]/g, " ").split(/[\s,;]+/).filter(Boolean);
  const [latitude, longitude] = tokens.map(Number);
  if (tokens.length !== 2 || !Number.isFinite(latitude) || !Number.isFinite(longitude)) {
    throw new Error("Enter a latitude and a longitude in decimal degrees, for example 40.3748, -105.6198");
  }
  if (Math.abs(latitude) > MAX_MAP_LATITUDE) throw new Error(`The latitude must be from -${MAX_MAP_LATITUDE} to ${MAX_MAP_LATITUDE}.`);
  if (Math.abs(longitude) > 180) throw new Error("The longitude must be from -180 to 180.");
  return [latitude, longitude];
}

// Loads the elevation of the new place first, so that the vehicle never stands there on the ground of the old place.
async function teleport(position) {
  let elevation = null, failure = null;
  try {
    elevation = await bakeElevation(basemapAnchor(position));
  } catch (error) {
    failure = error;
  }
  await api("/api/teleport", elevation ? { position, elevation } : { position });
  setEditing(false);
  showCoordinates(false);
  zones.show(false);
  setFollow(true);
  if (failure) alert(`The vehicle is at the new place, without its elevation: ${failure.message}`);
}

$("teleport").addEventListener("submit", async (event) => {
  event.preventDefault();
  const button = $("btn-teleport");
  button.disabled = true;
  button.textContent = "Loading…";
  try {
    await teleport(parsePosition($("teleport-position").value));
    $("teleport-position").blur();
  } catch (error) {
    alert(error.message);
  } finally {
    button.disabled = false;
    button.textContent = "Teleport";
  }
});

// ---------------------------------------------------------------- mode & commands

function showMode(mode) {
  $("tab-waypoints").classList.toggle("active", mode === "waypoints");
  $("tab-heading").classList.toggle("active", mode === "heading");
  $("waypoint-controls").hidden = mode !== "waypoints";
  $("heading-controls").hidden = mode !== "heading";
}

$("tab-waypoints").addEventListener("click", () => {
  showMode("waypoints");
  api("/api/preset", { name: $("preset").value }).catch(console.error);
});
$("tab-heading").addEventListener("click", () => {
  showMode("heading");
  if (state.frame) {
    $("heading").value = Math.round(normalizeDegrees(state.frame.vehicle.yaw * DEG));
    $("speed").value = Math.max(2, Math.round(state.frame.vehicle.speed * 2) / 2);
  }
  sendHeading();
});

let headingTimer = null;
function sendHeading() {
  $("heading-value").textContent = `${$("heading").value}°`;
  $("speed-value").textContent = `${Number($("speed").value).toFixed(1)} m/s`;
  clearTimeout(headingTimer);
  headingTimer = setTimeout(() => {
    api("/api/heading", { heading_deg: Number($("heading").value), speed: Number($("speed").value) }).catch(console.error);
  }, 60);
}
$("heading").addEventListener("input", sendHeading);
$("speed").addEventListener("input", sendHeading);
document.querySelectorAll(".compass button").forEach((button) => button.addEventListener("click", () => {
  $("heading").value = button.dataset.heading;
  sendHeading();
}));

$("preset").addEventListener("change", () => api("/api/preset", { name: $("preset").value }).catch(console.error));

// Shift-click: the draft point nearest the click changes between required and suggested.
function toggleNearestKind(x, y) {
  let nearest = null, best = Infinity;
  state.draft.forEach((point, index) => {
    const distance = Math.hypot(point[0] - x, point[1] - y);
    if (distance < best) { best = distance; nearest = index; }
  });
  if (nearest === null || best * state.camera.scale > 20) return;
  const point = state.draft[nearest];
  point[2] = point[2] === "suggested" ? "required" : "suggested";
}

// A point goes to the server as a pair when required, and as { point, kind } when suggested.
const pointToRequest = ([x, y, kind]) => kind === "suggested" ? { point: [x, y], kind } : [x, y];

// How far the vehicle can go beside the drawn route, when the operator sets less than the vehicle allows.
function mostOffset() {
  const text = $("edit-most-offset").value.trim();
  return text === "" ? {} : { most_offset: Number(text) };
}

// The planner answers later: the preview or the course comes with a new version in the frames.
// Loads the elevation around the route first, so that the planner judges the route on the real ground.
async function sendRoute(body) {
  try {
    const points = routePoints(body);
    // The smooth course swings out past its waypoints, the more the longer its legs are.
    const longestLeg = Math.max(0, ...points.slice(1).map(([x, y], i) => Math.hypot(x - points[i][0], y - points[i][1])));
    const swing = 0.2 * longestLeg;
    await extendElevation(points, ELEVATION_CLEARANCE + swing, ELEVATION_MARGIN + swing);
  } catch (error) {
    alert(`The elevation around the route did not load: ${error.message}. Past the loaded area, the ground keeps the height of its edge.`);
  }
  return api("/api/waypoints", body);
}

function setEditing(editing, draft = []) {
  if (editing) zones.show(false);
  state.editing = editing;
  state.draft = draft;
  $("edit-controls").hidden = !editing;
  $("btn-edit").classList.toggle("active", editing);
  world.style.cursor = editing ? "crosshair" : "default";
}
$("btn-edit").addEventListener("click", () => setEditing(!state.editing));

// Drops the route, the route that waits, the draft and the trail, and opens an empty draft.
$("btn-clear-route").addEventListener("click", async () => {
  try {
    await api("/api/clear", {});
    state.trail = [];
    $("edit-mode").value = "replace";
    showCoordinates(false);
    setEditing(true);
  } catch (error) {
    alert(error.message);
  }
});
$("btn-cancel-edit").addEventListener("click", () => setEditing(false));
$("btn-drive").addEventListener("click", async () => {
  if (state.draft.length < 2) { alert("Add at least two waypoints."); return; }
  try {
    await sendRoute({ frame: "map", points: state.draft.map(pointToRequest), closed: $("edit-closed").checked,
      mode: $("edit-mode").value, ...mostOffset() });
    setEditing(false);
  } catch (error) {
    alert(error.message);
  }
});

// ---------------------------------------------------------------- coordinate entry (map / wgs84 frames)

const COORD_FORMAT = {
  map: { digits: 2, hint: "One point per line: x, y in meters (x east, y north from the datum)." },
  wgs84: { digits: 8, hint: "One point per line: latitude, longitude in degrees. The points keep their place on the earth, whatever the datum of the map is." },
};

// Fill in the active course in the chosen frame, so the conversion is visible and editable.
function fillCoordinates() {
  const frame = $("coords-frame").value;
  const points = (frame === "wgs84" ? state.course.wgs84_waypoints : state.course.waypoints) || [];
  const digits = COORD_FORMAT[frame].digits;
  const kinds = state.course.kinds || [];
  $("coords-text").value = points.map(([a, b], index) =>
    `${a.toFixed(digits)}, ${b.toFixed(digits)}${kinds[index] === "suggested" ? ", suggested" : ""}`).join("\n");
  $("coords-hint").textContent = COORD_FORMAT[frame].hint;
  $("coords-closed").checked = Boolean(state.course.closed);
  if (state.course.datum) [$("datum-lat").value, $("datum-lon").value] = state.course.datum;
}

function parseCoordinates(text) {
  return text.split("\n").map((line) => line.trim()).filter((line) => line && !line.startsWith("#")).map((line, index) => {
    const tokens = line.split(/[\s,;]+/).filter(Boolean);
    const kind = ["required", "suggested"].includes(tokens[tokens.length - 1]) ? tokens.pop() : "required";
    const values = tokens.map(Number);
    if (values.length !== 2 || values.some((value) => !Number.isFinite(value))) {
      throw new Error(`Line ${index + 1}: expected two numbers and an optional kind, got "${line}"`);
    }
    return [values[0], values[1], kind];
  });
}

function showCoordinates(visible) {
  $("coords-panel").hidden = !visible;
  $("btn-coords").classList.toggle("active", visible);
  if (visible) { zones.show(false); fillCoordinates(); }
}
$("btn-coords").addEventListener("click", () => showCoordinates($("coords-panel").hidden));
$("btn-coords-cancel").addEventListener("click", () => showCoordinates(false));
$("coords-frame").addEventListener("change", fillCoordinates);
$("coords-panel").addEventListener("submit", async (event) => {
  event.preventDefault();
  try {
    const points = parseCoordinates($("coords-text").value);
    if (points.length < 2) throw new Error("Enter at least two waypoints.");
    await sendRoute({ frame: $("coords-frame").value, points: points.map(pointToRequest),
      closed: $("coords-closed").checked, mode: $("coords-mode").value });
    state.trail = [];
  } catch (error) {
    alert(error.message);
  }
});
$("btn-datum").addEventListener("click", async () => {
  try {
    await api("/api/datum", { datum: [Number($("datum-lat").value), Number($("datum-lon").value)] });
    state.course = await api("/api/course");
    fillCoordinates();
  } catch (error) {
    alert(error.message);
  }
});

// ---------------------------------------------------------------- gear and route approval

const setGear = (gear) => api("/api/gear", { gear }).catch((error) => alert(error.message));
const emergencyStop = () => api("/api/estop", {}).catch((error) => alert(error.message));
$("btn-estop").addEventListener("click", emergencyStop);
$("btn-estop-release").addEventListener("click", () => api("/api/estop/release", {}).catch((error) => alert(error.message)));
document.querySelectorAll("#gear button").forEach((button) =>
  button.addEventListener("click", () => setGear(button.dataset.gear)));
$("auto-approve").addEventListener("change", (event) =>
  api("/api/auto_approve", { auto_approve: event.target.checked }).catch(console.error));

async function approveRoute() {
  if (!state.pending.preview) return;
  try {
    await api("/api/approve", {});
    state.trail = [];
  } catch (error) {
    alert(error.message);
  }
}

// Drops the route that waits. With `edit`, its points open in the draft in their frame of entry, map XY.
async function rejectRoute(edit) {
  try {
    const rejected = await api("/api/reject", {});
    state.pending.preview = null;
    updateApproval();
    if (!edit) return;
    showMode("waypoints");
    $("edit-closed").checked = rejected.closed;
    $("edit-mode").value = rejected.mode;
    $("edit-most-offset").value = rejected.most_offset ?? "";
    setEditing(true, rejected.waypoints.map(([x, y], index) => [x, y, rejected.kinds[index]]));
  } catch (error) {
    alert(error.message);
  }
}
$("btn-approve").addEventListener("click", approveRoute);
$("btn-reject-edit").addEventListener("click", () => rejectRoute(true));
$("btn-reject").addEventListener("click", () => rejectRoute(false));

const action = (name) => api("/api/action", { action: name }).catch(console.error);
$("btn-pause").addEventListener("click", () => action("toggle_pause"));
$("btn-step").addEventListener("click", () => action("step"));
$("btn-reset").addEventListener("click", () => { state.samples = []; state.trail = []; action("reset"); });
$("btn-disturb").addEventListener("click", () => action("disturb"));

window.addEventListener("keydown", (event) => {
  // Esc engages the emergency stop from anywhere, also from a text field. Only the release button releases it.
  if (event.key === "Escape") { event.preventDefault(); emergencyStop(); return; }
  if (["INPUT", "SELECT", "TEXTAREA"].includes(event.target.tagName)) return;
  if (zones.editing()) return;// the operator types the name of the zone
  if (event.ctrlKey || event.metaKey || event.altKey) return;
  const headingMode = !$("heading-controls").hidden;
  if (event.key === " ") { event.preventDefault(); action("toggle_pause"); }
  else if (event.key === "r") { action("reset"); }
  else if (event.key === "d") { action("disturb"); }
  else if (event.key === "f") { setFollow(!state.follow); }
  else if (event.key === "h") { setHudVisible($("hud").hidden); }
  else if (event.key === "c") { setCostmapVisible(!state.costmap.enabled); }
  else if (event.key === "l") { setLocalCostmapVisible(!state.localCostmap.enabled); }
  else if (event.key === "p") { setGear("park"); }
  else if (event.key === "g") { setGear("drive"); }
  else if (event.key === "a") { approveRoute(); }
  else if (headingMode && (event.key === "ArrowLeft" || event.key === "ArrowRight")) {
    event.preventDefault();
    const step = event.key === "ArrowLeft" ? 15 : -15;
    $("heading").value = normalizeDegrees(Number($("heading").value) + step);
    sendHeading();
  } else if (headingMode && (event.key === "ArrowUp" || event.key === "ArrowDown")) {
    event.preventDefault();
    $("speed").value = Number($("speed").value) + (event.key === "ArrowUp" ? 1 : -1);
    sendHeading();
  }
});

// ---------------------------------------------------------------- knobs

const knobInputs = new Map();

function sliderToValue(knob, position) {
  if (knob.logarithmic) {
    const lo = Math.log10(knob.min), hi = Math.log10(knob.max);
    return Math.pow(10, lo + (position / 1000) * (hi - lo));
  }
  return knob.min + (position / 1000) * (knob.max - knob.min);
}

function valueToSlider(knob, value) {
  if (knob.logarithmic) {
    const lo = Math.log10(knob.min), hi = Math.log10(knob.max);
    return ((Math.log10(value) - lo) / (hi - lo)) * 1000;
  }
  return ((value - knob.min) / (knob.max - knob.min)) * 1000;
}

function formatKnob(knob, value) {
  const shown = value * knob.display_scale;
  if (knob.integer) return `${Math.round(shown)}${knob.unit ? " " + knob.unit : ""}`;
  const abs = Math.abs(shown);
  const text = abs !== 0 && abs < 0.01 ? shown.toExponential(1) : abs < 10 ? shown.toFixed(abs < 1 ? 3 : 2) : shown.toFixed(1);
  return `${text}${knob.unit ? " " + knob.unit : ""}`;
}

let knobTimer = null;
const pendingKnobs = {};
function queueKnob(key, value) {
  pendingKnobs[key] = value;
  clearTimeout(knobTimer);
  knobTimer = setTimeout(async () => {
    const body = { ...pendingKnobs };
    for (const k of Object.keys(pendingKnobs)) delete pendingKnobs[k];
    try {
      const result = await api("/api/knobs", body);
      syncKnobs(result.knobs);
    } catch (error) {
      console.error(error);
    }
  }, 120);
}

// The switch is a knob too, so that the panel and the checkbox show the same.
function syncShiftSwitch(knobs) {
  const knob = knobs.find(({ key }) => key === "shift_enabled");
  if (knob) $("shift-toggle").checked = knob.value > 0.5;
}
$("shift-toggle").addEventListener("change", async (event) => {
  try {
    const result = await api("/api/knobs", { shift_enabled: event.target.checked ? 1 : 0 });
    syncKnobs(result.knobs);
    if (state.pending.preview) await refreshPending(state.pending.version);
  } catch (error) {
    alert(error.message);
  }
});

function syncKnobs(knobs) {
  syncShiftSwitch(knobs);
  for (const knob of knobs) {
    const entry = knobInputs.get(knob.key);
    if (!entry) continue;
    entry.knob = knob;
    if (document.activeElement !== entry.input) entry.input.value = valueToSlider(knob, knob.value);
    entry.output.textContent = formatKnob(knob, knob.value);
    const defaults = state.knobDefaults[state.vehicle] || {};
    const changed = Math.abs(knob.value - defaults[knob.key]) > 1e-9 * Math.max(1, Math.abs(knob.value));
    entry.root.classList.toggle("changed", changed);
  }
}

function buildKnobs(config) {
  state.vehicle = config.vehicle;
  $("vehicle").value = config.vehicle_choice;
  syncShiftSwitch(config.knobs);
  $("terrain").value = config.terrain;
  $("surface").value = config.surface;
  if (!state.knobDefaults[config.vehicle]) {
    state.knobDefaults[config.vehicle] = Object.fromEntries(config.knobs.map((knob) => [knob.key, knob.value]));
  }
  const container = $("knobs");
  const openGroups = new Set([...container.querySelectorAll("details[open] summary")].map((el) => el.textContent));
  const hadGroups = container.children.length > 0;
  container.innerHTML = "";
  knobInputs.clear();
  const groups = new Map();
  for (const knob of config.knobs) {
    if (!groups.has(knob.group)) {
      const details = document.createElement("details");
      details.className = "knob-group";
      details.open = hadGroups ? openGroups.has(knob.group) : groups.size < 2;
      const summary = document.createElement("summary");
      summary.textContent = knob.group;
      details.append(summary);
      container.append(details);
      groups.set(knob.group, details);
    }
    const root = document.createElement("div");
    root.className = "knob";
    const label = document.createElement("label");
    label.textContent = knob.label;
    label.htmlFor = `knob-${knob.key}`;
    const output = document.createElement("span");
    output.className = "value";
    const input = document.createElement("input");
    input.type = "range";
    input.id = `knob-${knob.key}`;
    input.min = 0;
    input.max = 1000;
    input.step = 1;
    input.addEventListener("input", () => {
      const entry = knobInputs.get(knob.key);
      let value = sliderToValue(entry.knob, Number(input.value));
      if (entry.knob.integer) value = Math.round(value);
      output.textContent = formatKnob(entry.knob, value);
      queueKnob(knob.key, value);
    });
    root.append(label, output, input);
    groups.get(knob.group).append(root);
    knobInputs.set(knob.key, { knob, input, output, root });
  }
  syncKnobs(config.knobs);
}

$("btn-defaults").addEventListener("click", async () => {
  const result = await api("/api/knobs", state.knobDefaults[state.vehicle]);
  syncKnobs(result.knobs);
});

$("terrain").addEventListener("change", async () => {
  try {
    buildKnobs(await api("/api/terrain", { name: $("terrain").value }));
  } catch (error) {
    alert(error.message);
  }
});

$("surface").addEventListener("change", async () => {
  try {
    buildKnobs(await api("/api/surface", { name: $("surface").value }));
  } catch (error) {
    alert(error.message);
  }
});

$("vehicle").addEventListener("change", async () => {
  try {
    buildKnobs(await api("/api/vehicle", { name: $("vehicle").value }));
    state.trail = [];
  } catch (error) {
    alert(error.message);
  }
});

// ---------------------------------------------------------------- startup

async function start() {
  const config = await api("/api/knobs");
  for (const vehicle of config.vehicles) {
    const option = document.createElement("option");
    option.value = vehicle.name;
    option.textContent = vehicle.label;
    $("vehicle").append(option);
  }
  for (const terrain of config.terrains) {
    const option = document.createElement("option");
    option.value = terrain.name;
    option.textContent = terrain.name.replace("_", " ");
    option.title = terrain.description;
    $("terrain").append(option);
  }
  for (const surface of config.surfaces) {
    const option = document.createElement("option");
    option.value = surface.name;
    option.textContent = surface.name.replace("_", " ");
    option.title = surface.description;
    $("surface").append(option);
  }
  buildKnobs(config);
  for (const preset of config.presets) {
    const option = document.createElement("option");
    option.value = preset.name;
    option.textContent = preset.description;
    if (preset.name === "circuit") option.selected = true;
    $("preset").append(option);
  }
  connect();
  requestAnimationFrame(render);
}

start().catch((error) => setChip("chip-connection", `error: ${error.message}`, "bad"));

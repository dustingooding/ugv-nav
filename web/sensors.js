"use strict";

// The sensor panel: the sensor set, a switch for each sensor, and what the control side knows of its state. A sensor
// that is off gives no readings, as with its cable pulled. The vehicle drives on with the rest, but it stops without
// the IMU, and when its position gets too uncertain. With its navigation filter off, it uses the filter of the autopilot.
function createSensorPanel({ api }) {
  const $ = (id) => document.getElementById(id);
  const LABELS = {
    gnss: "GNSS",
    imu: "IMU",
    compass: "Compass",
    wheel_speed: "Wheel speed",
    steering: "Steering angle",
    drive: "Drive torque",
    navigation_filter: "Navigation filter",
  };
  const SOURCES = {
    none: "none",
    code_only: "GNSS, no corrections",
    rtk_float: "RTK float",
    rtk_fixed: "RTK fixed",
    external_filter: "autopilot",
    ground_truth: "simulator's truth",
  };
  const STALE_AGE = 1.0;// [s]
  const switches = new Map();
  let sets = [];

  const fail = (error) => alert(error.message);

  for (const [name, label] of Object.entries(LABELS)) {
    const input = document.createElement("input");
    input.type = "checkbox";
    input.setAttribute("role", "switch");
    input.addEventListener("change", () => api("/api/sensors", { sensor: name, on: input.checked }).catch(fail));
    const row = document.createElement("label");
    row.append(input, ` ${label}`);
    $("sensor-switches").append(row);
    switches.set(name, { input, row });
  }

  async function loadSets() {
    sets = await api("/api/sensor_sets");
    $("sensor-set").replaceChildren(...sets.map(({ name, description }) => {
      const option = new Option(name, name);
      option.title = description;
      return option;
    }));
  }
  $("sensor-set").addEventListener("change", (event) => api("/api/sensor_set", { name: event.target.value }).catch(fail));

  function badge(estimate, position) {
    if (!estimate) return ["starting", "warn"];
    if (estimate.age > STALE_AGE) return ["stale", "bad"];
    if ([position, estimate.heading_status, estimate.speed_status].includes("invalid")) return ["invalid", "bad"];
    if (estimate.from_backup) return ["autopilot's filter", "bad"];
    if (estimate.wheels_aid) return ["wheels carry speed", "warn"];
    if (position === "dead_reckoning") return ["dead reckoning", "warn"];
    if (estimate.heading_status !== "aligned") return ["aligning heading", "warn"];
    return ["aligned", "good"];
  }

  function update(frame) {
    if ($("sensor-set").value !== frame.sensor_set) $("sensor-set").value = frame.sensor_set;
    const off = [];
    for (const [name, { input, row }] of switches) {
      const sensor = frame.sensors[name];
      input.disabled = !sensor.available;
      input.checked = sensor.available && sensor.on;
      row.classList.toggle("unavailable", !sensor.available);
      row.title = sensor.available ? "" : "The vehicle does not have this sensor with its sensor set and drive.";
      if (!sensor.available) off.push(LABELS[name]);
    }
    const guided = off.length === switches.size;
    $("sensor-hint").hidden = off.length === 0;
    $("sensor-hint").textContent = guided ? "The autopilot has its own sensors."
      : frame.sensor_set === "perfect" ? "The simulator gives the true position and heading. Choose another set for GNSS and compass."
        : `Not in this set: ${off.join(", ")}.`;

    const estimate = frame.estimate;
    const [text, tone] = badge(estimate, estimate && estimate.position_status);
    $("estimate-state").textContent = text;
    $("estimate-state").className = `state-badge ${tone}`;
    const reckoning = estimate && estimate.position_status === "dead_reckoning";
    const rows = estimate ? [
      ["position from", reckoning ? `dead reckoning, last ${SOURCES[estimate.position_source]}` : SOURCES[estimate.position_source]],
      ["position ±1σ", `${estimate.position_deviation.toFixed(2)} m`],
      ["heading ±1σ", `${(estimate.heading_deviation * 180 / Math.PI).toFixed(2)}°`],
      ["speed ±1σ", `${estimate.speed_deviation.toFixed(3)} m/s`],
      ["age", `${estimate.age.toFixed(2)} s`],
      ["fixes rejected / resets", `${estimate.rejected_fixes} / ${estimate.position_resets}`],
    ] : [];
    $("estimate-rows").replaceChildren(...rows.map(([name, value]) => {
      const row = document.createElement("div");
      row.className = "row";
      row.append(...[name, value].map((content) => Object.assign(document.createElement("span"), { textContent: content })));
      return row;
    }));
  }

  loadSets().catch(console.error);
  return { update };
}

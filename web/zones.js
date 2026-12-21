"use strict";

// The zones on the map, and the panel where the operator draws and edits them. An edit is a draft until Save. Save and
// Delete send the whole list, which the vehicle obeys at once.
function createZones({ api, worldToScreen, colors, onEditStart }) {
  const $ = (id) => document.getElementById(id);
  const GRAB_PIXELS = 10;
  const KIND_NAMES = { keep_out: "keep-out", keep_in: "keep-in" };

  let version = -1;
  let zones = [];
  let draft = null;// { index (null: a new zone), corners, version of the list that it edits }
  let dragged = null;// index of the corner under the mouse

  // ---------------------------------------------------------------- list

  async function refresh(newVersion) {
    version = newVersion;
    try {
      const answer = await api("/api/zones");
      zones = answer.zones;
      version = answer.version;
    } catch (error) {
      console.error(error);
    }
    showList();
  }

  async function send(list) {
    await api("/api/zones", { frame: "map", zones: list });
    await refresh(version);
  }

  function button(text, title, action) {
    const element = document.createElement("button");
    element.type = "button";
    element.textContent = text;
    element.title = title;
    element.addEventListener("click", action);
    return element;
  }

  function showList() {
    $("zone-legend").hidden = zones.length === 0;
    $("zone-empty").hidden = zones.length > 0;
    $("zone-list").replaceChildren(...zones.map((zone, index) => {
      const row = document.createElement("li");
      const name = document.createElement("span");
      name.className = "zone-name";
      name.textContent = zone.name;
      const kind = document.createElement("span");
      kind.className = `zone-kind ${zone.kind}`;
      kind.textContent = KIND_NAMES[zone.kind];
      row.append(name, kind, button("Edit", "Change the name, the kind or the corners", () => edit(index)),
        button("Delete", "Remove the zone at once", () => remove(index)));
      return row;
    }));
  }

  async function remove(index) {
    const zone = zones[index];
    if (!confirm(`Delete the ${KIND_NAMES[zone.kind]} zone "${zone.name}"? The vehicle may then drive there.`)) return;
    if (zones[index] !== zone) { alert("The zones changed. Look at the list again."); return; }
    try {
      await send(zones.filter((_, i) => i !== index));
      stop();
    } catch (error) {
      alert(error.message);
    }
  }

  // ---------------------------------------------------------------- draft

  function start(index, name, kind, corners) {
    onEditStart();
    draft = { index, corners, version };
    dragged = null;
    $("zone-name").value = name;
    $("zone-kind").value = kind;
    $("zone-editor").hidden = false;
    $("zone-actions").hidden = true;
    $("zone-name").focus();
    $("zone-name").select();
  }

  function freeName(kind) {
    const base = KIND_NAMES[kind];
    let number = 1;
    while (zones.some((zone) => zone.name === `${base} ${number}`)) number += 1;
    return `${base} ${number}`;
  }

  const drawNew = (kind) => start(null, freeName(kind), kind, []);
  const edit = (index) =>
    start(index, zones[index].name, zones[index].kind, zones[index].boundary.map((corner) => [...corner]));

  function stop() {
    draft = null;
    dragged = null;
    $("zone-editor").hidden = true;
    $("zone-actions").hidden = false;
  }

  async function save() {
    if (!draft) return;
    if (draft.corners.length < 3) { alert("A zone needs at least three corners."); return; }
    if (draft.index !== null && draft.version !== version) {
      alert("The zones changed since you started this edit. Cancel, and edit the zone again.");
      return;
    }
    const kind = $("zone-kind").value;
    const zone = { name: $("zone-name").value.trim() || freeName(kind), kind, boundary: draft.corners };
    const list = draft.index === null ? [...zones, zone] : zones.map((old, i) => (i === draft.index ? zone : old));
    try {
      await send(list);
      stop();
    } catch (error) {
      alert(error.message);
    }
  }

  // ---------------------------------------------------------------- mouse, in pixels on the map

  function cornerAt(px, py) {
    let nearest = null, best = GRAB_PIXELS;
    draft.corners.forEach(([x, y], index) => {
      const [cx, cy] = worldToScreen(x, y);
      const distance = Math.hypot(cx - px, cy - py);
      if (distance <= best) { best = distance; nearest = index; }
    });
    return nearest;
  }

  // The index at which a corner on the edge near the pixel goes into the list. Null when no edge is near.
  function edgeAt(px, py) {
    if (draft.corners.length < 3) return null;
    const pixels = draft.corners.map(([x, y]) => worldToScreen(x, y));
    let nearest = null, best = GRAB_PIXELS;
    pixels.forEach(([ax, ay], index) => {
      const [bx, by] = pixels[(index + 1) % pixels.length];
      const length = (bx - ax) ** 2 + (by - ay) ** 2;
      const along = length > 0 ? Math.max(0, Math.min(1, ((px - ax) * (bx - ax) + (py - ay) * (by - ay)) / length)) : 0;
      const distance = Math.hypot(ax + along * (bx - ax) - px, ay + along * (by - ay) - py);
      if (distance < best) { best = distance; nearest = index + 1; }
    });
    return nearest;
  }

  // Takes the corner at the pixel, if any. True when the drag that follows moves it.
  function grab(px, py) {
    dragged = draft ? cornerAt(px, py) : null;
    return dragged !== null;
  }
  function moveTo(x, y) {
    if (draft && dragged !== null) draft.corners[dragged] = [x, y];
  }
  const drop = () => { dragged = null; };

  // Adds a corner: on the edge under the pixel, or after the last one.
  function click(px, py, x, y) {
    if (!draft || cornerAt(px, py) !== null) return;
    draft.corners.splice(edgeAt(px, py) ?? draft.corners.length, 0, [x, y]);
  }
  // Removes the corner at the pixel, or the last one.
  function undo(px, py) {
    if (draft && draft.corners.length > 0) draft.corners.splice(cornerAt(px, py) ?? draft.corners.length - 1, 1);
  }

  // ---------------------------------------------------------------- drawing

  const zoneColor = (kind) => (kind === "keep_out" ? colors.critical : colors.good);

  function trace(ctx, corners) {
    ctx.beginPath();
    corners.forEach(([x, y], i) => {
      const [px, py] = worldToScreen(x, y);
      if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
    });
    if (corners.length > 2) ctx.closePath();
  }

  // A keep-out zone is filled. A keep-in zone has only its edge, because the ground in it is free.
  function drawZone(ctx, zone) {
    trace(ctx, zone.boundary);
    if (zone.kind === "keep_out") {
      ctx.fillStyle = zoneColor(zone.kind);
      ctx.globalAlpha = 0.22;
      ctx.fill();
      ctx.globalAlpha = 1;
    }
    ctx.strokeStyle = zoneColor(zone.kind);
    ctx.lineWidth = 2.5;
    ctx.stroke();
    const pixels = zone.boundary.map(([x, y]) => worldToScreen(x, y));
    const mean = (axis) => pixels.reduce((sum, pixel) => sum + pixel[axis], 0) / pixels.length;
    const top = pixels.reduce((highest, pixel) => (pixel[1] < highest[1] ? pixel : highest));
    const [lx, ly] = zone.kind === "keep_out" ? [mean(0), mean(1)] : [top[0] + 6, top[1] + 14];
    ctx.font = "12px system-ui, sans-serif";
    ctx.textAlign = zone.kind === "keep_out" ? "center" : "left";
    ctx.textBaseline = "middle";
    ctx.lineWidth = 3;
    ctx.strokeStyle = colors.surface;
    ctx.strokeText(zone.name, lx, ly);
    ctx.fillStyle = colors.textPrimary;
    ctx.fillText(zone.name, lx, ly);
  }

  function drawDraft(ctx) {
    trace(ctx, draft.corners);
    ctx.strokeStyle = colors.warning;
    ctx.fillStyle = colors.warning;
    ctx.lineWidth = 2;
    ctx.setLineDash([6, 4]);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.globalAlpha = 0.12;
    if (draft.corners.length > 2 && $("zone-kind").value === "keep_out") ctx.fill();
    ctx.globalAlpha = 1;
    for (const [x, y] of draft.corners) {
      const [px, py] = worldToScreen(x, y);
      ctx.fillRect(px - 5, py - 5, 10, 10);
    }
  }

  function draw(ctx) {
    ctx.save();
    zones.forEach((zone, index) => {
      ctx.globalAlpha = 1;
      if (!draft || draft.index !== index) drawZone(ctx, zone);
    });
    if (draft) drawDraft(ctx);
    ctx.restore();
  }

  // ---------------------------------------------------------------- panel

  function show(visible) {
    $("zones-panel").hidden = !visible;
    $("btn-zones").classList.toggle("active", visible);
    if (visible) onEditStart(); else stop();
  }

  $("btn-zones").addEventListener("click", () => show($("zones-panel").hidden));
  $("btn-zones-close").addEventListener("click", () => show(false));
  $("btn-zone-keep-out").addEventListener("click", () => drawNew("keep_out"));
  $("btn-zone-keep-in").addEventListener("click", () => drawNew("keep_in"));
  $("btn-zone-cancel").addEventListener("click", stop);
  $("zones-panel").addEventListener("submit", (event) => { event.preventDefault(); save(); });

  return { refresh, draw, grab, moveTo, drop, click, undo, show,
    version: () => version, editing: () => draft !== null };
}

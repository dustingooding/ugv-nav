"use strict";

// Driver HUD: a steering wheel, the brake and gas pedals and a speedometer, drawn from each telemetry frame. It shows
// what the vehicle does (the actuators) and, as ghost marks, what the controller asks of it (the command).

const HUD_WHEEL_LOCK_DEGREES = 135;// wheel rotation at full lock
const HUD_SPEEDO_SWEEP = 240;// degrees of arc from zero to the top of the scale
const HUD_SLIP_WARNING = 0.3;// [m/s] lateral slip that lights the SLIP lamp
const HUD_LOW_GRIP = 0.5;// surface grip multiplier below which the GRIP lamp lights
const SVG_NS = "http://www.w3.org/2000/svg";

function hudClamp(value, low, high) {
  return Math.min(high, Math.max(low, value));
}

// A point on a circle at `degrees` clockwise from straight up.
function hudPolar(cx, cy, radius, degrees) {
  const radians = (degrees * Math.PI) / 180;
  return [cx + radius * Math.sin(radians), cy - radius * Math.cos(radians)];
}

// An SVG arc path from `start` to `end` degrees (clockwise from straight up).
function hudArc(cx, cy, radius, start, end) {
  if (Math.abs(end - start) < 0.01) return "";
  const [x0, y0] = hudPolar(cx, cy, radius, start);
  const [x1, y1] = hudPolar(cx, cy, radius, end);
  const large = Math.abs(end - start) > 180 ? 1 : 0;
  const sweep = end > start ? 1 : 0;
  return `M ${x0.toFixed(2)} ${y0.toFixed(2)} A ${radius} ${radius} 0 ${large} ${sweep} ${x1.toFixed(2)} ${y1.toFixed(2)}`;
}

// The smallest "nice" speed scale (5, 10, 15, 20, 30, 40 ...) at or above `speed`.
function hudSpeedScale(speed) {
  const steps = [5, 10, 15, 20, 30, 40, 50, 60, 80, 100];
  return steps.find((step) => step >= speed) ?? Math.ceil(speed / 50) * 50;
}

function createHud(root) {
  const element = (id) => root.querySelector(`[data-hud="${id}"]`);
  const parts = {
    wheel: element("wheel"),
    steerFill: element("steer-fill"),
    steerCommand: element("steer-command"),
    steerValue: element("steer-value"),
    brakeFill: element("brake-fill"),
    brakeCommand: element("brake-command"),
    gasFill: element("gas-fill"),
    gasCommand: element("gas-command"),
    speedFill: element("speed-fill"),
    speedTarget: element("speed-target"),
    speedValue: element("speed-value"),
    speedScale: element("speed-scale"),
    speedTicks: element("speed-ticks"),
    slipLamp: element("lamp-slip"),
    gripLamp: element("lamp-grip"),
    arrivedLamp: element("lamp-arrived"),
    estoppedLamp: element("lamp-estopped"),
    gearLetters: [...element("gear").querySelectorAll("b")],
    grade: element("grade"),
  };
  const pedalHeight = Number(parts.gasFill.dataset.height);
  const pedalBottom = Number(parts.gasFill.dataset.bottom);
  let scale = 0;
  let scaledVehicle = null;

  function drawSpeedTicks() {
    parts.speedTicks.replaceChildren();
    const count = scale <= 20 ? scale / 5 : scale / 10;
    for (let i = 0; i <= count; ++i) {
      const angle = -HUD_SPEEDO_SWEEP / 2 + (HUD_SPEEDO_SWEEP * i) / count;
      const [x0, y0] = hudPolar(60, 60, 44, angle);
      const [x1, y1] = hudPolar(60, 60, 50, angle);
      const tick = document.createElementNS(SVG_NS, "line");
      tick.setAttribute("x1", x0); tick.setAttribute("y1", y0);
      tick.setAttribute("x2", x1); tick.setAttribute("y2", y1);
      parts.speedTicks.appendChild(tick);
    }
    parts.speedScale.textContent = `0–${scale} m/s`;
  }

  // The speedometer scale only grows, so the needle does not jump as the scale changes. A new vehicle starts it again.
  function updateScale(frame, speed, target) {
    if (frame.vehicle.kind !== scaledVehicle) { scale = 0; scaledVehicle = frame.vehicle.kind; }
    const wanted = hudSpeedScale(Math.max(Math.abs(speed), Math.abs(target), frame.heading_command.speed, 1));
    if (wanted > scale) { scale = wanted; drawSpeedTicks(); }
  }

  function setPedal(fill, marker, fraction, commanded) {
    const height = pedalHeight * hudClamp(fraction, 0, 1);
    fill.setAttribute("y", pedalBottom - height);
    fill.setAttribute("height", height);
    const markerY = pedalBottom - pedalHeight * hudClamp(commanded, 0, 1);
    marker.setAttribute("y1", markerY);
    marker.setAttribute("y2", markerY);
    marker.style.opacity = commanded > 0.005 ? 1 : 0;
  }

  function updateSteering(vehicle, command) {
    const limit = vehicle.turn_limit > 0 ? vehicle.turn_limit : 1;
    const fraction = hudClamp(vehicle.turn / limit, -1, 1);
    const commanded = hudClamp(command.turn / limit, -1, 1);
    // Positive turn is to the left, so the wheel turns counterclockwise.
    const angle = -fraction * HUD_WHEEL_LOCK_DEGREES;
    parts.wheel.setAttribute("transform", `rotate(${angle.toFixed(2)} 60 60)`);
    parts.steerFill.setAttribute("d", hudArc(60, 60, 54, 0, angle));
    parts.steerFill.classList.toggle("at-lock", Math.abs(fraction) > 0.97);
    const [cx, cy] = hudPolar(60, 60, 54, -commanded * HUD_WHEEL_LOCK_DEGREES);
    parts.steerCommand.setAttribute("cx", cx);
    parts.steerCommand.setAttribute("cy", cy);
    const side = Math.abs(vehicle.turn) < 0.05 ? "" : vehicle.turn > 0 ? " L" : " R";
    const unit = vehicle.turn_unit === "deg" ? "°" : ` ${vehicle.turn_unit}`;
    parts.steerValue.textContent = `${Math.abs(vehicle.turn).toFixed(vehicle.turn_unit === "deg" ? 1 : 0)}${unit}${side}`;
  }

  // The pedals show the drive or brake that the actuators apply, not the tire force on the ground.
  function updatePedals(frame) {
    const drive = frame.vehicle.applied_drive;
    const commanded = frame.command.acceleration;
    const gasLimit = frame.limits.acceleration > 0 ? frame.limits.acceleration : 1;
    const brakeLimit = frame.limits.deceleration > 0 ? frame.limits.deceleration : 1;
    setPedal(parts.gasFill, parts.gasCommand, drive / gasLimit, commanded / gasLimit);
    setPedal(parts.brakeFill, parts.brakeCommand, -drive / brakeLimit, -commanded / brakeLimit);
  }

  function updateSpeedometer(frame) {
    const speed = frame.vehicle.speed;
    const target = frame.target.speed;
    updateScale(frame, speed, target);
    const start = -HUD_SPEEDO_SWEEP / 2;
    const toAngle = (value) => start + HUD_SPEEDO_SWEEP * hudClamp(Math.abs(value) / scale, 0, 1);
    parts.speedFill.setAttribute("d", hudArc(60, 60, 47, start, toAngle(speed)));
    parts.speedFill.classList.toggle("reverse", speed < -0.05);
    parts.speedTarget.setAttribute("transform", `rotate(${toAngle(target).toFixed(2)} 60 60)`);
    parts.speedValue.textContent = Math.abs(speed).toFixed(1);
  }

  function updateLamps(vehicle) {
    parts.slipLamp.classList.toggle("lit", Math.abs(vehicle.slip) > HUD_SLIP_WARNING);
    parts.gripLamp.classList.toggle("lit", vehicle.grip < HUD_LOW_GRIP);
    const grade = vehicle.grade;
    const arrow = Math.abs(grade) < 0.5 ? "▬" : grade > 0 ? "◢" : "◣";
    parts.grade.textContent = `${arrow} ${Math.abs(grade).toFixed(1)}%`;
  }

  function updateGuidance(guidance) {
    parts.arrivedLamp.classList.toggle("lit", guidance.arrived);
    parts.estoppedLamp.classList.toggle("lit", guidance.emergency_stopped);
    const causes = {
      solver: ": the controller's solves failed",
      state: ": the estimate lost the speed or the heading",
    };
    parts.estoppedLamp.title = `the emergency stop is latched${causes[guidance.emergency_stop_cause] || ""}`;
    for (const letter of parts.gearLetters) letter.classList.toggle("lit", letter.dataset.gear === guidance.gear);
  }

  return {
    update(frame) {
      updateSteering(frame.vehicle, frame.command);
      updatePedals(frame);
      updateSpeedometer(frame);
      updateLamps(frame.vehicle);
      updateGuidance(frame.guidance);
    },
  };
}

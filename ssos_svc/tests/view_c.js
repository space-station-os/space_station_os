"use strict";
const assert = require("node:assert/strict");
require("../src/view/c.js");
const view = globalThis.ViewC;
const noop = () => {};
function render(mode, row, side = 0) {
  const labels = [], arrows = [], paths = [];
  const ctx = {
    save: noop, restore: noop, setLineDash: noop, fillRect: noop, beginPath: noop,
    lineTo: noop, stroke: noop, fill: noop,
    moveTo: (...xy) => paths.push(xy),
    fillText: text => labels.push(text),
    createLinearGradient: () => ({addColorStop: noop})
  };
  const g = {mode, row, side, ctx, arrow: (...args) => arrows.push(args)};
  view.draw(g);
  const metrics = view.metrics(g);
  assert.equal(metrics.length, 3);
  assert.doesNotMatch(JSON.stringify([metrics, labels]), /undefined|NaN/);
  return {labels, arrows, paths, metrics, color: view.color(g)};
}

const state = {temperature_k: 293.15, soc: 0.8, unserved_energy_j: 0};
const interval = {pv_extracted_w: 200, bus_available_w: 197, demand_w: 100,
  served_w: 100, unserved_w: 0, shed: false, battery_charge_w: 40,
  battery_discharge_w: 0, heat_input_w: 600, heat_rejected_w: 0};
const row = {state, interval, profile_id: "T6"};
const panel = render("thermal", row);
assert.equal(panel.color, "#62bcff");
assert.equal(panel.color, render("thermal", row, 1).color);
assert.equal(panel.arrows.length, 1);
assert.deepEqual(panel.arrows[0][1], [-0.5, 0, 0]);
const cooling = render("thermal", {state: {...state, temperature_k: 353.15},
  interval: {heat_input_w: 0, heat_rejected_w: 600}});
assert.equal(cooling.color, "#ff775b");
assert.deepEqual(cooling.arrows[0][0], [-0.5, 0, 0]);

const charging = render("eps", row);
assert.ok(charging.labels.includes("In 40.0 W"));
const overload = render("eps", {profile_id: "T4-E", state, interval: {...interval,
  served_w: 0, demand_w: 6251, unserved_w: 6251, shed: true, pv_extracted_w: 0,
  bus_available_w: 0, battery_charge_w: 0, battery_discharge_w: 52.6}});
assert.ok(overload.labels.includes("LOAD SHED"));
assert.ok(overload.labels.includes("Out 52.6 W"));
assert.equal(overload.metrics[1][1], "6251.0 W");
assert.notEqual(charging.color, overload.color);
assert.equal(overload.paths.length, 2); // Battery arrow shaft and head only.
const ideal = render("eps", {profile_id: "T4-I", state: {...state, soc: null}, interval});
assert.ok(ideal.labels.includes("No battery"));
const end = {...row, interval: null};
assert.equal(render("thermal", end).arrows.length, 0);
assert.equal(render("thermal", end).metrics[1][1], "—");
assert.equal(render("eps", end).paths.length, 0);
assert.equal(render("eps", end).metrics[0][1], "—");
assert.ok(render("eps", end).labels.includes("SOC 80.000%"));
console.log("Thermal and EPS overlays passed.");

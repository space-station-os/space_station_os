'use strict';
const assert = require('node:assert/strict');
require('../src/view/b.js');

const {shadow, metrics, draw} = globalThis.ViewB;
const arrows = [], lines = [];
const interval = {sun_body: [-1, 0, 0], visible_fraction: 0, irradiance_w_m2: 0, earth_eclipse: false};
const moving = {component_id: 'moving', center_body_m: [-3, 0, 0]};
const g = {
  mode: 'light', side: 0, parts: [moving],
  row: {k: 0, profile_id: 'T6', interval, state: {omega_body_rad_s: [0, 0, 0]}},
  mass: {com_body_m: [1, 1, 0], applied_inertia_com_body_kg_m2: [[6.5,3,0],[3,6.5,0],[0,0,12.5]]},
  arrow: (...a) => arrows.push(a), line: (...a) => lines.push(a)
};
assert.equal(shadow(g).length, 4);
assert.equal(metrics(g)[0][1], 'Blocked');
draw(g);
assert.equal(lines.length, 4);
assert.ok(lines.every(([, p]) => p[0] === -3.5));

moving.center_body_m = [-3, .5, 0];
interval.visible_fraction = .5;
interval.irradiance_w_m2 = 500;
assert.ok(shadow(g).every(([x,y]) => x === -.5 && y >= 0));
lines.length = 0;
draw(g);
assert.equal(lines.filter(([, p]) => p[0] === -.5).length, 2);
// Projected centers (0.3,-0.2) to (0.2,-0.3): area .8² - .1²/2.
interval.sun_body = [-1,.1,.1].map(v => v / Math.sqrt(1.02));
interval.visible_fraction = .365;
assert.equal(shadow(g).length, 5);
interval.visible_fraction = .5;
assert.throws(() => shadow(g), /disagrees/);

moving.center_body_m = [0, 3, 0];
interval.visible_fraction = 1;
assert.deepEqual(shadow(g), []);
interval.earth_eclipse = true;
interval.irradiance_w_m2 = 0;
lines.length = 0;
draw(g);
assert.equal(lines.length, 0);
assert.equal(metrics(g)[0][1], 'Eclipse');
interval.earth_eclipse = false;
interval.sun_body = [1,0,0];
interval.visible_fraction = 0;
assert.deepEqual(shadow(g), []);
draw(g);
assert.equal(lines.length, 0);

g.mode = 'gnc';
arrows.length = 0;
draw(g);
assert.deepEqual(arrows.map(a => a[3]), ['τ', 'α₀']);
assert.equal(metrics(g)[0][1], (-12/133).toFixed(5));
const [x, y] = arrows[1][1];
assert.ok(Math.abs((y-1)/(x-1) + 12/26) < 1e-10);
g.row.k = 1;
g.row.state.omega_body_rad_s = [2,-1,0];
arrows.length = 0;
draw(g);
assert.deepEqual(arrows.map(a => a[3]), ['H', 'ω']);
assert.equal(metrics(g)[1][1], Math.hypot(10,-.5).toFixed(5));
g.row.interval = null;
assert.equal(metrics(g)[2][1], '—');
g.mode = 'light';
assert.deepEqual(shadow(g), []);
assert.ok(metrics(g).every(([,v]) => v === '—'));
g.row.interval = {sun_body:[1,0,0], visible_fraction:1, irradiance_w_m2:0};
assert.throws(()=>shadow(g), /back-facing/);
assert.equal(metrics(g)[1][1], '—');

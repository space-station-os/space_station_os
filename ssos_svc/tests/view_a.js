"use strict";
const assert = require("node:assert/strict");
const {cases} = require("../fixtures/stations.json");
require("../src/view/a.js");
const view = globalThis.ViewA;
const refs = {
  A: [[0, 0, 0], .5, 18.5, 18.5, 0],
  B: [[1, 1, 0], 6.5, 6.5, 12.5, 3],
  Half: [[0, 1/6, 0], 2/3, 18.5, 56/3, 1.5]
};
const near = (a, b) => assert(Math.abs(a - b) < 1e-10);
function mass(id) {
  const [com, x, y, z, xy] = refs[id];
  return {com_body_m: com, total_mass_kg: 3,
    inertia_com_body_kg_m2: [[x, xy, 0], [xy, y, 0], [0, 0, z]]};
}
for (const id of Object.keys(refs)) {
  const m = mass(id), axes = view.principal(m);
  for (const [i, a] of axes.entries()) {
    near(Math.hypot(...a.axis), 1);
    near(3 * a.radius ** 2, a.moment);
    if (i) assert(axes[i - 1].moment <= a.moment);
  }
  m.inertia_com_body_kg_m2.forEach((row, i) => row.forEach((v, j) =>
    near(axes.reduce((sum, a) => sum + a.moment * a.axis[i] * a.axis[j], 0), v)));
}
assert.deepEqual(view.principal(mass("B")).map(a => a.moment), [3.5, 9.5, 12.5]);
const parts = id => cases.find(c => c.case_id === id).components;
for (const [a, b] of [["A", "B"], ["B", "A"], ["A", "A"], ["Half", "B"]]) {
  for (const mode of ["config", "mass"]) {
    const metrics = [];
    for (const side of [0, 1]) {
      const here = side ? b : a, there = side ? a : b;
      const lines = [], arrows = [], noop = () => {};
      const g = {mode, side, parts: parts(here), other: parts(there),
        mass: mass(here), otherMass: mass(there), project: p => p,
        ctx: {save: noop, restore: noop, beginPath: noop, moveTo: noop, lineTo: noop,
          arc: noop, stroke: noop, fill: noop},
        line: (...args) => lines.push(args), arrow: (...args) => arrows.push(args), label: noop};
      view.draw(g);
      const moved = side && a !== b;
      assert.equal(arrows.length, moved ? 1 : 0);
      assert.equal(lines.filter(x => x[4]).length, moved && mode === "config" ? 12 : 0);
      if (moved) {
        const point = id => mode === "mass" ? refs[id][0] :
          parts(id).find(p => p.component_id === "moving").center_body_m;
        assert.deepEqual(arrows[0].slice(0, 2), [point(a), point(b)]);
      }
      metrics.push(view.metrics(g));
      assert.equal(metrics[side].length, 3);
    }
    assert.deepEqual(metrics[0][1], metrics[1][1]);
    if (a === "A" && b === "B")
      assert.equal(metrics[0][1][1], mode === "mass" ? "1, 1, 0" : "3, 3, 0");
  }
}
console.log("Configuration and mass overlays passed.");

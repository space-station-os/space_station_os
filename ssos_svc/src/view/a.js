// Body-frame annotations for the G0 axis-aligned cubes.
(() => {
  "use strict";
  const left = "#55d9c2", right = "#ffb865", white = "#f4f8fc", slate = "#acbfd3";
  const moving = parts => parts.find(p => p.component_id === "moving");
  const add = (p, axis, r) => p.map((x, j) => x + r * axis[j]);
  const delta = (g, here, there) => g.side ? add(here, there, -1) : add(there, here, -1);
  const fmt = a => a.map(v => Number(v.toFixed(3))).join(", ");

  // The three G0 arrangements are planar. Z is principal, so only XY needs rotation.
  function principal(mass) {
    const [[xx, xy, xz], [, yy, yz], [, , zz]] = mass.inertia_com_body_kg_m2;
    if (xz !== 0 || yz !== 0) throw Error("Expected planar G0 inertia");
    const angle = Math.atan2(2 * xy, xx - yy) / 2;
    const c = Math.cos(angle), s = Math.sin(angle);
    const mid = (xx + yy) / 2, spread = Math.hypot((xx - yy) / 2, xy);
    const axes = [[-s, c, 0], [c, s, 0], [0, 0, 1]];
    return [mid - spread, mid + spread, zz].map((moment, i) => ({
      moment, axis: axes[i], radius: Math.sqrt(moment / mass.total_mass_kg)
    })).sort((a, b) => a.moment - b.moment);
  }

  function ghost(g, part) {
    const corners = Array.from({length: 8}, (_, k) =>
      part.center_body_m.map((x, i) => x + (k & (1 << i) ? .5 : -.5) * part.size_m[i]));
    corners.forEach((p, k) => {
      for (const mask of [1, 2, 4]) {
        if (!(k & mask)) g.line(p, corners[k | mask], left, 1.5, true);
      }
    });
  }

  function marker(g, p, color) {
    const [x, y] = g.project(p), ctx = g.ctx;
    ctx.beginPath();
    ctx.arc(x, y, 5, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = "#0b1826";
    ctx.lineWidth = 2;
    ctx.stroke();
  }

  function drawMass(g) {
    const com = g.mass.com_body_m, prior = g.otherMass.com_body_m;
    const axes = principal(g.mass), color = g.side ? right : left;
    const ctx = g.ctx;
    ctx.beginPath();
    axes.forEach((a, i) => {
      const b = axes[(i + 1) % 3];
      for (let k = 0; k <= 64; k++) {
        const t = k * Math.PI / 32;
        const p = add(add(com, a.axis, a.radius * Math.cos(t)), b.axis, b.radius * Math.sin(t));
        const [x, y] = g.project(p);
        if (k) ctx.lineTo(x, y);
        else ctx.moveTo(x, y);
      }
    });
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.25;
    ctx.stroke();
    axes.forEach(({axis, radius}, i) => {
      const end = add(com, axis, radius);
      g.line(add(com, axis, -radius), end, slate, 1.5);
      g.label(end, "I" + (i + 1), white);
    });
    if (g.side && com.some((v, i) => v !== prior[i])) {
      marker(g, prior, left);
      g.arrow(prior, com, white, "Δ COM");
    }
    marker(g, com, color);
    g.label(com, "COM", white);
  }

  function draw(g) {
    g.ctx.save();
    if (g.mode === "mass") {
      drawMass(g);
    } else {
      const before = moving(g.other), pos = moving(g.parts).center_body_m;
      if (g.side && pos.some((v, i) => v !== before.center_body_m[i])) {
        ghost(g, before);
        g.arrow(before.center_body_m, pos, right, "Move");
      }
      for (const p of g.parts) g.label(p.center_body_m, p.component_id, white);
    }
    g.ctx.restore();
  }

  function metrics(g) {
    if (g.mode === "mass") {
      const com = g.mass.com_body_m;
      return [
        ["COM · m", fmt(com)],
        ["Δ COM · m", fmt(delta(g, com, g.otherMass.com_body_m))],
        ["I1, I2, I3 · kg·m²", fmt(principal(g.mass).map(a => a.moment))]
      ];
    }
    const pos = moving(g.parts).center_body_m;
    return [
      ["Moving · m", fmt(pos)],
      ["Δ position · m", fmt(delta(g, pos, moving(g.other).center_body_m))],
      ["Total mass", g.mass.total_mass_kg + " kg"]
    ];
  }

  function legend(mode) {
    return mode === "mass"
      ? "Body XYZ · Δ = right − left. Rings show radii of gyration √(I/M) in metres. Equal moments admit multiple axis choices."
      : "Body XYZ · Δ = right − left. Dashed cube marks the original position. The arrow shows displacement, not a motion path.";
  }

  globalThis.ViewA = {draw, metrics, legend, principal};
})();

// G0 body-frame overlays. The frame supplies the physics and the recorded
// visible fraction constrains the geometry used to illustrate it.
globalThis.ViewB = (() => {
  'use strict';
  const gold = '#ffda81', blue = '#91bfff', pink = '#efabeb';
  const offset = (p, v, d) => p.map((x, i) => x + d * v[i]);
  const moving = g => g.parts.find(p => p.component_id === 'moving').center_body_m;

  // Sutherland-Hodgman clipping in the receiver's YZ plane.
  function clip(poly, a, b, c) {
    const out = [];
    let p = poly[poly.length - 1];
    for (const q of poly) {
      const d = a * p[1] + b * p[2] - c;
      const e = a * q[1] + b * q[2] - c;
      if ((d > 0) !== (e > 0)) out.push(p.map((v, i) => v + (q[i] - v) * (d / (d - e))));
      if (e <= 0) out.push(q);
      p = q;
    }
    return out;
  }

  function shadow(g) {
    const interval = g.row.interval;
    if (!interval) return [];
    if (interval.sun_body[0] >= 0) {
      if (interval.visible_fraction !== 0) throw Error('Invalid back-facing visibility');
      return [];
    }
    const [sx, y, z] = interval.sun_body;
    const x = -sx;
    const [cx, cy, cz] = moving(g);
    const depth = -0.5 - cx;
    let poly = [];
    if (cx < 0) {
      // Bounds of the unit square swept along the projected blocker depth.
      poly = [[-.5, -.5, -.5], [-.5, .5, -.5], [-.5, .5, .5], [-.5, -.5, .5]];
      for (const sign of [-1, 1]) {
        poly = clip(poly, sign*x, 0, .5*(x + Math.abs(y)) + sign*(x*cy - depth*y));
        poly = clip(poly, 0, sign*x, .5*(x + Math.abs(z)) + sign*(x*cz - depth*z));
        poly = clip(poly, sign*z, -sign*y,
          .5*(Math.abs(y) + Math.abs(z)) + sign*(z*cy - y*cz));
      }
    }
    let area = 0;
    poly.forEach((p, i) => {
      const q = poly[(i + 1) % poly.length];
      area += (p[1] * q[2] - p[2] * q[1]) / 2;
    });
    if (!(Math.abs(1 - area - interval.visible_fraction) <= 1e-9)) {
      throw Error('Shadow area disagrees with recorded visibility');
    }
    return interval.earth_eclipse || area <= 0 ? [] : poly;
  }

  // Trace from the receiver toward the Sun. The far intersection is
  // the first surface reached by incoming sunlight.
  function stopDistance(p, sun, center) {
    if (center[0] >= 0) return 0;
    let near = 0, far = Infinity;
    for (let i = 0; i < 3; ++i) {
      const d = center[i] - p[i];
      if (sun[i] === 0) {
        if (Math.abs(d) > .5) return 0;
      } else {
        const a = (d - .5) / sun[i], b = (d + .5) / sun[i];
        near = Math.max(near, Math.min(a, b));
        far = Math.min(far, Math.max(a, b));
      }
    }
    return near <= far ? far : 0;
  }

  function rays(g) {
    const i = g.row.interval;
    if (!i || i.earth_eclipse || i.sun_body[0] >= 0) return;
    const sun = i.sun_body, center = moving(g);
    for (const y of [-.32, -.12, .12, .32]) {
      const p = [-.5, y, y * .6];
      const hit = stopDistance(p, sun, center);
      const end = offset(p, sun, hit);
      const start = offset(p, sun, hit + 1.5);
      g.line(start, end, hit ? '#ffac72' : gold, 1.6);
      g.arrow(start, offset(p, sun, hit + .45), hit ? '#ffac72' : gold, '');
    }
  }

  function vectors(g) {
    const omega = g.row.state.omega_body_rad_s;
    const tensor = g.mass.applied_inertia_com_body_kg_m2;
    const h = tensor.map(r => r.reduce((a, x, i) => a + x * omega[i], 0));
    const tau = g.row.interval && g.row.profile_id === 'T6' && g.row.k === 0 ? 1 : 0;
    // At rest and under the initial +X pulse, alpha = I^-1 e_x.
    const [[a, b, c], [, d, e], [, , f]] = tensor;
    const first = [d*f - e*e, c*e - b*f, b*e - c*d];
    const det = a*first[0] + b*first[1] + c*first[2];
    const alpha = first.map(x => tau * x / det);
    return {omega, h, tau, alpha};
  }

  function draw(g) {
    if (g.mode === 'light') return rays(g);
    if (g.mode !== 'gnc') return;
    const {omega, h, tau, alpha} = vectors(g);
    const origin = g.mass.com_body_m;
    // Direction glyphs of distinct lengths remain legible when collinear.
    for (const [v, length, color, name] of [
      [h, 2.2, blue, 'H'], [omega, 1.35, g.side ? '#ffb865' : '#55d9c2', 'ω'],
      [[tau, 0, 0], 1.35, pink, 'τ'], [alpha, 2.2, gold, 'α₀']
    ]) {
      const norm = Math.hypot(...v);
      if (norm > 0) g.arrow(origin, offset(origin, v, length / norm), color, name);
    }
  }

  function metrics(g) {
    if (g.mode === 'gnc') {
      const {omega, h, tau, alpha} = vectors(g);
      return [tau ? ['α₀y · rad/s²', alpha[1].toFixed(5)] :
                    ['|ω| · rad/s', Math.hypot(...omega).toFixed(5)],
              ['|H| · N·m·s', Math.hypot(...h).toFixed(5)],
              ['τx · N·m', g.row.interval ? String(tau) : '—']];
    }
    const i = g.row.interval;
    const condition = !i ? '—' : i.earth_eclipse ? 'Eclipse' :
      i.sun_body[0] >= 0 ? 'Back / edge' : i.visible_fraction === 0 ? 'Blocked' :
      i.visible_fraction === 1 ? 'Clear' : 'Partial';
    return [['center.-X', condition],
            ['Visible', i && i.sun_body[0] < 0 ? (100 * i.visible_fraction).toFixed(2) + '%' : '—'],
            ['Flux · W/m²', i ? i.irradiance_w_m2.toFixed(2) : '—']];
  }

  function legend(mode) {
    return mode === 'gnc'
      ? 'COM directions only · ω angular rate · H angular momentum · τ input torque · α₀ initial acceleration from I⁻¹τ · Dashed trail in inertial views'
      : 'center.-X · Gold rays reach the face · Orange rays stop at the blocker · Visibility excludes Earth eclipse';
  }

  return {draw, metrics, shadow, legend};
})();

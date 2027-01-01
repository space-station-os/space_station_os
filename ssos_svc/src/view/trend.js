// G0 quantities sampled at the left edge of each interval. State includes step N.
globalThis.Trend = (() => {
  "use strict";
  const $ = id => document.getElementById(id);
  const finite = Number.isFinite;
  const percent = x => finite(x) ? 100 * x : NaN;
  const deg = x => finite(x) ? Math.acos(Math.max(-1, Math.min(1, x))) * 180 / Math.PI : NaN;
  const defaults = {config: "visibility", mass: "rate", gnc: "wy", light: "irradiance",
                    thermal: "temperature", eps: "pv"};
  const metrics = {
    irradiance: ["Irradiance", "W/m²", (s, i) => i?.irradiance_w_m2],
    visibility: ["Front-lit visibility", "%", (s, i) => percent(i?.visible_fraction)],
    incidence: ["Incidence angle", "°", (s, i) => {
      const x = i?.sun_body?.[0];
      return finite(x) ? deg(-x) : NaN;
    }],
    rotation: ["Attitude angle from initial", "°", s => {
      const w = s.q_eci_from_body_xyzw?.[3];
      return finite(w) ? 2 * deg(Math.abs(w)) : NaN;
    }],
    rate: ["Body rate magnitude", "rad/s", s => {
      const w = s.omega_body_rad_s;
      return w?.length === 3 && w.every(finite) ? Math.hypot(...w) : NaN;
    }],
    wx: ["Body rate X", "rad/s", s => s.omega_body_rad_s?.[0]],
    wy: ["Body rate Y", "rad/s", s => s.omega_body_rad_s?.[1]],
    wz: ["Body rate Z", "rad/s", s => s.omega_body_rad_s?.[2]],
    torque: ["Commanded torque X", "N·m", (s, i, k, cfg) =>
      i ? (k ? cfg.torque_body_nm_after_k0 : cfg.torque_body_nm_at_k0)?.[0] : NaN],
    pv: ["PV extracted", "W", (s, i) => i?.pv_extracted_w],
    potential: ["PV potential", "W", (s, i) => i?.pv_potential_w],
    demand: ["Load demand", "W", (s, i) => i?.demand_w],
    served: ["Load served", "W", (s, i) => i?.served_w],
    unserved: ["Load unserved", "W", (s, i) => i?.unserved_w],
    charge: ["Battery charge", "W", (s, i) => i?.battery_charge_w],
    discharge: ["Battery discharge", "W", (s, i) => i?.battery_discharge_w],
    soc: ["Battery SOC", "%", s => percent(s.soc)],
    temperature: ["Panel temperature", "K", s => s.temperature_k],
    incoming: ["Heat input", "W", (s, i) => i?.heat_input_w],
    outgoing: ["Heat rejected", "W", (s, i) => i?.heat_rejected_w]
  };
  const keys = Object.keys(metrics);
  const left = 75, right = 10;
  let data, n, lastMode, background, cacheKey;

  function build(runs) {
    n = runs[0].lines.length - 1;
    data = runs.map(({lines, meta}) => {
      if (n < 1 || lines.length !== n + 1) throw Error("Timeline lengths disagree");
      const series = {id: meta.case_id, eclipse: new Uint8Array(n), shed: new Uint8Array(n)};
      for (const key of keys) series[key] = new Float64Array(n + 1).fill(NaN);
      lines.forEach((line, k) => {
        const row = JSON.parse(line), i = row.interval;
        if (row.k !== k || row.time_ns !== k * meta.time.step_ns || row.run_id !== meta.run_id ||
            row.case_id !== meta.case_id || row.profile_id !== meta.profile_id ||
            (k === n) !== (i === null)) throw Error("Timeline mismatch at step " + k);
        if (row.quality !== "VALID") return;
        if (i) {
          series.eclipse[k] = i.earth_eclipse === true;
          series.shed[k] = i.shed === true;
        }
        for (const key of keys) {
          const v = metrics[key][2](row.state, i, k, meta.settings);
          if (finite(v)) series[key][k] = v;
        }
      });
      return series;
    });
    $("metric").replaceChildren(...keys.map(key => {
      const [name, unit] = metrics[key];
      return new Option(name + " · " + unit, key);
    }));
    lastMode = cacheKey = null;
  }

  function fmt(v, digits = 6) {
    return finite(v) ? String(Number(v.toPrecision(digits))) : "—";
  }

  function graph(key, w, h, ratio) {
    const bitmap = document.createElement("canvas");
    bitmap.width = Math.round(w * ratio);
    bitmap.height = Math.round(h * ratio);
    const ctx = bitmap.getContext("2d");
    ctx.scale(ratio, ratio);
    const x = k => left + (w - left - right) * k / n;
    const top = 12, bottom = h - 22;
    let lo = Infinity, hi = -Infinity;
    for (const run of data) for (const v of run[key]) {
      if (finite(v)) { lo = Math.min(lo, v); hi = Math.max(hi, v); }
    }
    ctx.font = "11px monospace";
    ctx.fillStyle = "#a4b6ca";
    if (!finite(lo)) {
      ctx.fillText("No recorded values for this profile", left, h / 2);
      return bitmap;
    }
    if (lo === hi) {
      const pad = Math.abs(lo) * .01 || 1;
      lo -= pad;
      hi += pad;
    }
    const y = v => top + (bottom - top) * (hi - v) / (hi - lo);
    // Mark contiguous intervals for either side without blending adjacent samples.
    function shade(field, color, y0, height) {
      ctx.fillStyle = color;
      let start = null;
      for (let k = 0; k <= n; k++) {
        if (data[0][field][k] || data[1][field][k]) start ??= k;
        else if (start !== null) {
          ctx.fillRect(x(start), y0, Math.max(1, x(k) - x(start)), height);
          start = null;
        }
      }
    }
    shade("eclipse", "#334b66", top, bottom - top);
    shade("shed", "#ff8787", top - 6, 4);
    ctx.fillStyle = "#a4b6ca";
    ctx.textAlign = "right";
    for (const v of [lo, (hi + lo) / 2, hi]) {
      ctx.fillText(fmt(v, 7), left - 6, y(v) + 4, left - 8);
      ctx.fillStyle = "#49647c";
      ctx.fillRect(left, y(v), w - left - right, .6);
      ctx.fillStyle = "#a4b6ca";
    }
    const divisions = Math.max(1, Math.floor((w - left - right) / 110));
    for (let j = 0; j <= divisions; j++) {
      const k = Math.round(n * j / divisions);
      ctx.textAlign = j === divisions ? "right" : j === 0 ? "left" : "center";
      ctx.fillText((k / 10).toFixed(1) + " s", x(k), h - 4);
    }
    data.forEach((run, side) => {
      ctx.strokeStyle = side ? "#ffb865" : "#55d9c2";
      ctx.lineWidth = 1.7;
      ctx.setLineDash(side ? [6, 4] : []);
      ctx.beginPath();
      let connected = false;
      run[key].forEach((v, k) => {
        if (!finite(v)) { connected = false; return; }
        const level = y(v);
        if (connected) ctx.lineTo(x(k), level);
        else ctx.moveTo(x(k), level);
        if (k < n) ctx.lineTo(x(k + 1), level);
        connected = true;
      });
      ctx.stroke();
    });
    return bitmap;
  }

  function render(mode, k) {
    if (!data) return;
    const select = $("metric"), canvas = $("trend");
    if (mode !== lastMode) select.value = defaults[mode];
    lastMode = mode;
    const key = select.value, w = canvas.clientWidth, h = canvas.clientHeight;
    data.forEach((run, side) => {
      const value = run[key][k];
      $(side ? "bv" : "av").textContent = (side ? "R " : "L ") + run.id + "  " +
        (finite(value) ? fmt(value) + " " + metrics[key][1] : "—");
    });
    if (w <= left + right || !h) return;
    const ratio = globalThis.devicePixelRatio || 1;
    const identity = [key, w, h, ratio].join("/");
    if (identity !== cacheKey) {
      background = graph(key, w, h, ratio);
      canvas.width = background.width;
      canvas.height = background.height;
      cacheKey = identity;
    }
    const ctx = canvas.getContext("2d");
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    ctx.drawImage(background, 0, 0);
    ctx.fillStyle = "#f0f6ff";
    ctx.fillRect((left + k / n * (w - left - right)) * ratio, 4 * ratio, 1.5 * ratio, (h - 22) * ratio);
  }

  function seekAt(event) {
    const r = $("trend").getBoundingClientRect();
    const t = (event.clientX - r.left - left) / Math.max(1, r.width - left - right);
    return Math.round(Math.max(0, Math.min(1, t)) * n);
  }
  return {build, render, seekAt};
})();

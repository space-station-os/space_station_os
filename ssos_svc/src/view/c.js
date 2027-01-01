// One thermal node and one power channel. State survives the terminal boundary.
globalThis.ViewC = (() => {
  "use strict";
  const ink = "#f0f6ff", slate = "#a9bfd3", neutral = "#52677b";
  const red = "#ff8790", gold = "#ffb865", cool = "#62bcff", mint = "#55d9c2";
  const thermalStops = [cool, mint, "#ffd276", "#ff775b"];
  const clamp = x => Math.min(1, Math.max(0, x));
  const finite = Number.isFinite;
  const fmt = (v, unit, n = 1) => finite(v) ? v.toFixed(n) + " " + unit : "—";
  const watts = v => fmt(v, "W");
  const temperature = t => fmt(t, "K", 3);
  const ideal = row => row.profile_id === "T4-I";
  const scale = t => clamp((t - 293.15) / 60);

  function ramp(stops, x) {
    const u = clamp(x) * (stops.length - 1);
    const k = Math.min(Math.floor(u), stops.length - 2);
    return "#" + [1, 3, 5].map(i => {
      const byte = j => parseInt(stops[j].slice(i, i + 2), 16);
      return Math.round(byte(k) + (u - k) * (byte(k + 1) - byte(k)))
        .toString(16).padStart(2, "0");
    }).join("");
  }

  function color({mode, row}) {
    if (mode === "thermal") {
      const t = row.state.temperature_k;
      return finite(t) ? ramp(thermalStops, scale(t)) : neutral;
    }
    const p = row.interval?.pv_extracted_w;
    return finite(p) ? ramp(["#355477", gold], p / 200) : neutral;
  }

  function metrics({mode, row}) {
    const i = row.interval;
    return mode === "thermal" ? [
      ["Panel", temperature(row.state.temperature_k)],
      ["Heat input", watts(i?.heat_input_w)],
      ["Heat rejected", watts(i?.heat_rejected_w)]
    ] : [
      ["PV output", watts(i?.pv_extracted_w)],
      ["Unserved", watts(i?.unserved_w)],
      ["Unserved energy", fmt(row.state.unserved_energy_j, "J")]
    ];
  }

  function legend(mode) {
    return mode === "thermal"
      ? "center.-X · One uniform node · Heat in (amber) and out (blue)"
      : "center.-X · PV output 0–200 W · Arrow width shows relative power (shared 0–200 W scale)";
  }

  function text(ctx, x, y, value, fill = ink, size = 12) {
    ctx.font = "600 " + size + "px system-ui, sans-serif";
    ctx.fillStyle = fill;
    ctx.fillText(value, x, y);
  }

  function thermal(g) {
    const {ctx, row, arrow} = g;
    const t = row.state.temperature_k;
    const i = row.interval;
    const origin = [-0.5, 0, 0];
    if (i?.heat_input_w > 0) arrow([-1.5, 0, 1.6], origin, gold, "Heat in");
    if (i?.heat_rejected_w > 0) arrow(origin, [-0.5, 1.4, 1.6], cool, "Heat out");

    const gradient = ctx.createLinearGradient(97, 0, 503, 0);
    thermalStops.forEach((s, k) => gradient.addColorStop(k / 3, s));
    ctx.fillStyle = gradient;
    ctx.fillRect(97, 319, 406, 6);
    text(ctx, 52, 322, "293.15 K", slate);
    text(ctx, 548, 322, "353.15 K", slate);
    if (finite(t)) {
      const x = 97 + 406 * scale(t);
      ctx.fillStyle = ink;
      ctx.fillRect(x - 1.5, 315, 3, 14);
      text(ctx, x, 306, temperature(t));
    }
  }

  function flow(ctx, x, y, end, fill, powerW, bendY = y) {
    ctx.beginPath();
    ctx.moveTo(x, y);
    ctx.lineTo(x, bendY);
    ctx.lineTo(end, bendY);
    ctx.lineTo(end, y);
    ctx.strokeStyle = fill;
    ctx.lineWidth = 1 + 4 * clamp(powerW / 200);
    ctx.stroke();
    const angle = Math.atan2(y - bendY, bendY === y ? end - x : 0);
    ctx.beginPath();
    ctx.moveTo(end, y);
    for (const a of [angle - 0.52, angle + 0.52]) {
      ctx.lineTo(end - 8 * Math.cos(a), y - 8 * Math.sin(a));
    }
    ctx.fillStyle = fill;
    ctx.fill();
  }

  function power({ctx, row, side}) {
    const i = row.interval;
    const accent = side ? gold : mint;
    ctx.fillStyle = "#0b1826";
    ctx.fillRect(10, 262, 580, 75);
    if (ideal(row)) {
      text(ctx, 520, 291, "No battery", slate);
      text(ctx, 520, 312, "Ideal sink", ink);
    } else {
      const soc = row.state.soc;
      text(ctx, 520, 279, finite(soc) ? "SOC " + (soc * 100).toFixed(3) + "%" : "SOC —");
      ctx.fillStyle = neutral;
      ctx.fillRect(463, 291, 114, 6);
      if (finite(soc)) {
        ctx.fillStyle = accent;
        ctx.fillRect(463, 291, 114 * clamp(soc), 6);
      }
    }
    if (!i) {
      text(ctx, 215, 299, "Final state · No power interval", slate);
      return;
    }
    function node(x, name, value, fill) {
      text(ctx, x, 278, name, fill);
      text(ctx, x, 298, watts(value), ink, 14);
    }
    node(60, "PV", i.pv_extracted_w, gold);
    node(357, ideal(row) ? "Sink" : "Served", i.served_w, i.shed ? red : accent);
    if (ideal(row)) {
      if (i.served_w > 0) flow(ctx, 106, 290, 306, mint, i.served_w);
      text(ctx, 206, 315, "Direct extraction", slate);
      return;
    }
    node(199, "Bus · PV in", i.bus_available_w, slate);
    if (i.bus_available_w > 0) flow(ctx, 106, 290, 149, gold, i.bus_available_w);
    if (i.served_w > 0) flow(ctx, 250, 290, 304, mint, i.served_w);
    text(ctx, 357, 316, "Demand " + watts(i.demand_w), slate, 11);
    if (i.shed || i.unserved_w > 1e-6) {
      text(ctx, 78, 319, i.shed ? "LOAD SHED" : "SHORTFALL", red);
    }
    const charge = i.battery_charge_w > 0;
    const p = charge ? i.battery_charge_w : i.battery_discharge_w;
    if (p > 0) flow(ctx, charge ? 199 : 520, 314, charge ? 520 : 199, accent, p, 329);
    const status = !finite(p) ? "—" : p > 0 ? (charge ? "In " : "Out ") + watts(p) : "Idle";
    text(ctx, 520, 307, status, slate, 11);
  }

  function draw(g) {
    g.ctx.save();
    g.ctx.textAlign = "center";
    g.ctx.textBaseline = "middle";
    g.ctx.setLineDash([]);
    if (g.mode === "thermal") thermal(g);
    else power(g);
    g.ctx.restore();
  }

  return {draw, metrics, legend, color};
})();

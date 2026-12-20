/* Dilution of precision: how satellite geometry turns range noise into position noise.
 *   each satellite i gives a row  g_i = [-e_E, -e_N, -e_U, 1]   (unit line-of-sight vector, plus clock)
 *   Q = (Gᵀ G)⁻¹      HDOP = √(Q_EE + Q_NN)   VDOP = √Q_UU   GDOP = √trace Q
 *   position σ ≈ DOP × σ_range (UERE)
 * Sky plot: centre is straight up, edge is the horizon. Drag the satellites.
 * Usage: <div class="kb-widget" data-widget="gnss-dop"></div>
 */
KB.register("gnss-dop", (el) => {
  const w = KB.ui(el, {
    height: 340,
    caption: "Drag satellites around the sky. Centre = overhead, outer ring = horizon.",
    controls: [
      { k: "mask", label: "Elevation mask [°] (buildings, trees)", min: 0, max: 60, step: 1, value: 10 },
      { k: "uere", label: "Range error σ (UERE) [m]", min: 0.1, max: 10, step: 0.1, value: 3 },
      { k: "preset", label: "Layout", options: ["Spread out", "Urban canyon", "All clustered"], value: "Spread out" },
    ],
    onChange: (k) => { if (k === "preset") load(); draw(); },
  }, draw);
  const presets = {
    "Spread out": [[80, 30], [35, 20], [30, 140], [40, 250], [25, 320], [55, 200], [15, 90]],
    "Urban canyon": [[75, 10], [60, 180], [65, 350], [55, 190], [70, 170], [50, 5], [20, 90]],
    "All clustered": [[50, 40], [60, 55], [45, 70], [55, 30], [65, 45], [40, 50], [12, 230]],
  };
  let sats = [];
  function load() { sats = presets[w.p.preset].map(([el, az]) => ({ el, az })); }
  load();
  let view = null, drag = -1;
  const R = 1;

  const toXY = (s) => { const r = (R * (90 - s.el)) / 90, a = (s.az * Math.PI) / 180; return [r * Math.sin(a), r * Math.cos(a)]; };

  function dop(list) {
    if (list.length < 4) return null;
    const G = list.map((s) => {
      const e = (s.el * Math.PI) / 180, a = (s.az * Math.PI) / 180;
      return [-Math.cos(e) * Math.sin(a), -Math.cos(e) * Math.cos(a), -Math.sin(e), 1];
    });
    const Q = KB.M.inv(KB.M.mul(KB.M.T(G), G));
    const gd = Math.sqrt(Q[0][0] + Q[1][1] + Q[2][2] + Q[3][3]);
    if (!isFinite(gd) || gd > 1e3 || Q.some((r, i) => r[i] < 0)) return { bad: true };
    return { H: Math.sqrt(Q[0][0] + Q[1][1]), V: Math.sqrt(Q[2][2]), G: gd, P: Math.sqrt(Q[0][0] + Q[1][1] + Q[2][2]) };
  }

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const side = Math.min(H - 20, W * 0.55);
    view = KB.view({ x: 10, y: 10, w: side, h: side }, [-1.1, 1.1], [-1.1, 1.1], true);
    const v = view;
    // rings and mask
    ctx.fillStyle = c.red; ctx.globalAlpha = 0.1; ctx.beginPath();
    ctx.arc(v.X(0), v.Y(0), R * v.s, 0, 2 * Math.PI); ctx.arc(v.X(0), v.Y(0), ((90 - w.p.mask) / 90) * R * v.s, 0, 2 * Math.PI, true);
    ctx.fill(); ctx.globalAlpha = 1;
    ctx.strokeStyle = c.grid; ctx.lineWidth = 1; ctx.fillStyle = c.muted;
    [0, 30, 60].forEach((e) => { ctx.beginPath(); ctx.arc(v.X(0), v.Y(0), ((90 - e) / 90) * R * v.s, 0, 2 * Math.PI); ctx.stroke(); ctx.fillText(`${e}°`, v.X(0) + 3, v.Y(((90 - e) / 90) * R) + 12); });
    KB.path(ctx, v, [[-R, 0], [R, 0]], c.grid, 1); KB.path(ctx, v, [[0, -R], [0, R]], c.grid, 1);
    ctx.fillText("N", v.X(0) - 3, v.Y(R) - 4); ctx.fillText("E", v.X(R) + 4, v.Y(0) + 4);
    ctx.fillText("S", v.X(0) - 3, v.Y(-R) + 12); ctx.fillText("W", v.X(-R) - 14, v.Y(0) + 4);
    const used = sats.filter((s) => s.el >= w.p.mask);
    sats.forEach((s) => { const [x, y] = toXY(s), ok = s.el >= w.p.mask; KB.dot(ctx, v, x, y, 7, ok ? c.line : c.faint, !ok); });
    // ---- readout panel with bars
    const d = dop(used);
    const x0 = 30 + side, bw = W - x0 - 20;
    ctx.fillStyle = c.fg; ctx.font = "12px Inter, sans-serif";
    ctx.fillText(`${used.length} satellites above the mask`, x0, 30);
    if (!d || d.bad) {
      ctx.fillStyle = c.red; ctx.fillText(!d ? "Need at least 4: x, y, z and the receiver clock" : "Geometry too poor to solve", x0, 54);
    } else {
      const rows = [["HDOP", d.H], ["VDOP", d.V], ["PDOP", d.P], ["GDOP", d.G]];
      rows.forEach(([n, val], i) => {
        const y = 56 + i * 34, len = Math.min(1, val / 10) * bw;
        ctx.fillStyle = val < 2 ? c.green : val < 5 ? c.amber : c.red; ctx.globalAlpha = 0.8; ctx.fillRect(x0, y, len, 14); ctx.globalAlpha = 1;
        ctx.fillStyle = c.fg; ctx.fillText(`${n} ${val.toFixed(2)}`, x0 + 4, y + 26);
      });
      ctx.fillStyle = c.muted;
      ctx.fillText(`horizontal σ ≈ ${(d.H * w.p.uere).toFixed(1)} m`, x0, 200);
      ctx.fillText(`vertical σ ≈ ${(d.V * w.p.uere).toFixed(1)} m`, x0, 218);
    }
    ctx.font = "11px Inter, sans-serif";
    w.say(d && !d.bad
      ? `HDOP ${d.H.toFixed(2)} × UERE ${w.p.uere} m ≈ <b>${(d.H * w.p.uere).toFixed(1)} m</b> horizontal (1σ). Below 2 is good, above 5 is poor. Vertical is almost always worse because no satellites are below you.`
      : `Not enough satellites for a fix. Lower the mask or drag more satellites into the clear sky.`);
  }

  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") {
      let best = 0.12; drag = -1;
      sats.forEach((s, i) => { const [sx, sy] = toXY(s), dd = Math.hypot(sx - x, sy - y); if (dd < best) { best = dd; drag = i; } });
    } else if (kind === "drag" && drag >= 0) {
      const r = Math.min(R, Math.hypot(x, y));
      sats[drag] = { el: 90 * (1 - r / R), az: ((Math.atan2(x, y) * 180) / Math.PI + 360) % 360 };
      draw();
    } else if (kind === "up") drag = -1;
  });
  w.canvas.classList.add("kb-draggable");
});

/* Dense mapping with a truncated signed distance field (TSDF), in 2D.
 * A range sensor visits a few poses. For every beam, cells near the hit get the projective signed distance
 *   d = (measured range) − (distance of the cell along the beam),   clipped to [−τ, τ]
 * and each cell keeps a running weighted average  D ← (W·D + d)/(W + 1),  W ← W + 1.
 * The surface is where D crosses zero. Averaging many noisy scans gives a smooth, accurate surface;
 * a Euclidean distance field (ESDF) can then be computed from it for planning.
 */
KB.register("tsdf-fusion", (el) => {
  const w = KB.ui(el, {
    height: 360,
    controls: [
      { k: "scans", label: "Scans fused", min: 1, max: 24, step: 1, value: 6 },
      { k: "noise", label: "Range noise σ [cm]", min: 0, max: 15, step: 0.5, value: 5 },
      { k: "tau", label: "Truncation τ [m]", min: 0.1, max: 0.8, step: 0.05, value: 0.3 },
      { k: "view", label: "Show", options: ["TSDF", "Weights", "ESDF (distance to surface)"], value: "TSDF" },
      { k: "truth", check: true, label: "True shapes", value: true },
    ],
  }, draw);
  const XR = [0, 10], YR = [0, 6.5], RES = 0.08, GX = Math.round(10 / RES), GY = Math.round(6.5 / RES);
  // World: signed distance of the union of shapes (negative inside).
  const shapes = [
    { t: "c", x: 3, y: 4.3, r: 0.8 }, { t: "b", x: 6.6, y: 4.6, hw: 1.1, hh: 0.55 },
    { t: "c", x: 7.6, y: 1.7, r: 0.6 }, { t: "b", x: 2.4, y: 1.4, hw: 0.5, hh: 0.9 },
  ];
  const sdf1 = (s, x, y) => {
    if (s.t === "c") return Math.hypot(x - s.x, y - s.y) - s.r;
    const dx = Math.abs(x - s.x) - s.hw, dy = Math.abs(y - s.y) - s.hh;
    return Math.hypot(Math.max(dx, 0), Math.max(dy, 0)) + Math.min(Math.max(dx, dy), 0);
  };
  const box = (x, y) => Math.min(x - XR[0], XR[1] - x, y - YR[0], YR[1] - y); // walls of the room
  const world = (x, y) => Math.min(box(x, y), ...shapes.map((s) => sdf1(s, x, y)));
  function cast(x, y, a) { // sphere tracing
    let t = 0; for (let i = 0; i < 200; i++) { const d = world(x + t * Math.cos(a), y + t * Math.sin(a)); if (d < 1e-3) return t; t += d; if (t > 12) break; } return null;
  }
  // Sensor poses on a loop through the free space.
  const poses = [];
  for (let k = 0; k < 24; k++) { const s = (k / 24) * 2 * Math.PI; poses.push([5 + 2.9 * Math.cos(s) * 0.85, 3.1 + 1.6 * Math.sin(s) * 0.85]); }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const D = new Float32Array(GX * GY), Wt = new Float32Array(GX * GY), r = KB.rng(5), tau = w.p.tau, sn = w.p.noise / 100;
    const nb = 120;
    for (let k = 0; k < w.p.scans; k++) {
      const [px, py] = poses[(k * 7) % 24];
      for (let b = 0; b < nb; b++) {
        const a = (b / nb) * 2 * Math.PI + 0.013 * k, t = cast(px, py, a); if (t === null) continue;
        const z = t + sn * r.normal(), ca = Math.cos(a), sa = Math.sin(a);
        for (let s = Math.max(0, z - tau); s <= z + tau; s += RES * 0.5) {
          const gx = Math.floor((px + s * ca - XR[0]) / RES), gy = Math.floor((py + s * sa - YR[0]) / RES);
          if (gx < 0 || gy < 0 || gx >= GX || gy >= GY) continue;
          const i = gy * GX + gx, d = Math.max(-tau, Math.min(tau, z - s));
          D[i] = (Wt[i] * D[i] + d) / (Wt[i] + 1); Wt[i] = Math.min(Wt[i] + 1, 100);
        }
      }
    }
    const v = KB.axes(g, XR, YR, { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    const cs = RES * v.s + 0.5, maxW = Math.max(1, ...Wt);
    // Zero crossings (surface) by linear interpolation between neighbouring observed cells.
    const surf = [];
    for (let gy = 0; gy < GY; gy++) for (let gx = 0; gx < GX; gx++) {
      const i = gy * GX + gx; if (!Wt[i]) continue;
      [[1, 0], [0, 1]].forEach(([ox, oy]) => {
        const jx = gx + ox, jy = gy + oy; if (jx >= GX || jy >= GY) return; const j = jy * GX + jx;
        if (!Wt[j] || Math.sign(D[i]) === Math.sign(D[j]) || Math.abs(D[i]) >= tau || Math.abs(D[j]) >= tau) return;
        const f = D[i] / (D[i] - D[j]);
        surf.push([XR[0] + (gx + 0.5 + f * ox) * RES, YR[0] + (gy + 0.5 + f * oy) * RES, gx, gy]);
      });
    }
    let esdf = null;
    if (w.p.view.startsWith("ESDF")) { // brute-force distance to the extracted surface points (fine at this size)
      esdf = new Float32Array(GX * GY);
      const sp = surf.filter((_, k) => k % 2 === 0);
      for (let gy = 0; gy < GY; gy++) for (let gx = 0; gx < GX; gx++) {
        const x = XR[0] + (gx + 0.5) * RES, y = YR[0] + (gy + 0.5) * RES; let m = 1e9;
        for (const q of sp) { const d = (q[0] - x) ** 2 + (q[1] - y) ** 2; if (d < m) m = d; }
        esdf[gy * GX + gx] = Math.sqrt(m);
      }
    }
    for (let gy = 0; gy < GY; gy++) for (let gx = 0; gx < GX; gx++) {
      const i = gy * GX + gx, X = v.X(XR[0] + gx * RES), Y = v.Y(YR[0] + (gy + 1) * RES);
      if (esdf) {
        const t = Math.min(1, esdf[i] / 1.5); ctx.fillStyle = `hsl(${200 - 160 * t}, 70%, ${35 + 30 * t}%)`; ctx.globalAlpha = 0.75;
      } else {
        if (!Wt[i]) continue;
        if (w.p.view === "Weights") { ctx.fillStyle = c.acc; ctx.globalAlpha = 0.1 + 0.8 * Wt[i] / maxW; }
        else { const t = D[i] / tau; ctx.fillStyle = t >= 0 ? c.red : c.line; ctx.globalAlpha = 0.12 + 0.6 * Math.abs(t); }
      }
      ctx.fillRect(X, Y, cs, cs);
    }
    ctx.globalAlpha = 1;
    if (w.p.truth) {
      ctx.strokeStyle = c.fg; ctx.lineWidth = 1.2; ctx.setLineDash([4, 3]);
      shapes.forEach((s) => { ctx.beginPath(); if (s.t === "c") ctx.arc(v.X(s.x), v.Y(s.y), s.r * v.s, 0, 2 * Math.PI); else ctx.rect(v.X(s.x - s.hw), v.Y(s.y + s.hh), 2 * s.hw * v.s, 2 * s.hh * v.s); ctx.stroke(); });
      ctx.strokeRect(v.X(XR[0]), v.Y(YR[1]), 10 * v.s, 6.5 * v.s); ctx.setLineDash([]);
    }
    surf.forEach((q) => KB.dot(ctx, v, q[0], q[1], 1.3, c.fg));
    for (let k = 0; k < w.p.scans; k++) { const [px, py] = poses[(k * 7) % 24]; KB.dot(ctx, v, px, py, 4, c.amber); }
    const err = surf.length ? Math.sqrt(surf.reduce((a, q) => a + world(q[0], q[1]) ** 2, 0) / surf.length) : NaN;
    const obs = Wt.reduce((a, x) => a + (x > 0 ? 1 : 0), 0);
    w.say(`<span style="color:${c.amber}">●</span> sensor poses &nbsp;<span style="color:${c.red}">■</span> D &gt; 0, free side of the surface &nbsp;<span style="color:${c.line}">■</span> D &lt; 0, behind the surface &nbsp;<b>·</b> extracted surface (D = 0)<br>` +
      `${w.p.scans} scan(s) × ${nb} beams · ${obs} of ${GX * GY} cells observed · RMS distance of extracted surface to the true one: <b>${(100 * err).toFixed(1)} cm</b> (range noise ${w.p.noise} cm)`);
  }
});

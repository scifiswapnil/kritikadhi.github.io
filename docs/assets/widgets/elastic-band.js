/* Elastic band (after PythonRobotics PathPlanning/ElasticBands). The path is a chain of bubbles; each bubble's
 * radius is its clearance ρ to the nearest obstacle. Every iteration each bubble moves along
 *   F = k_c [ (b_{i−1} − b_i)/‖·‖ + (b_{i+1} − b_i)/‖·‖ ]  +  k_r (ρ₀ − ρ) ∇ρ   (repulsion only when ρ < ρ₀)
 * Bubbles are added where neighbours stop overlapping and removed where they are redundant.
 */
KB.register("elastic-band", (el) => {
  const w = KB.ui(el, {
    height: 330,
    caption: "Drag the grey obstacles into the band and watch it deform instead of being re-planned.",
    controls: [
      { k: "kc", label: "Contraction gain k_c", min: 0, max: 0.5, step: 0.01, value: 0.15 },
      { k: "kr", label: "Repulsion gain k_r", min: 0, max: 1, step: 0.01, value: 0.4 },
      { k: "rho0", label: "Influence distance ρ₀ [m]", min: 0.3, max: 3, step: 0.05, value: 1.5 },
      { k: "reset", button: "Reset band" },
    ],
    onButton: () => reset(),
  }, null);
  const OB = [[4, 2.2, 0.8], [7.5, -0.6, 0.9], [11, 1.4, 0.7]], S = [0, 0], G = [15, 0];
  let band, view, drag = -1;
  function reset() { band = []; for (let k = 0; k <= 30; k++) band.push([S[0] + ((G[0] - S[0]) * k) / 30, 3.2 * Math.sin((Math.PI * k) / 30)]); }   // a deliberately loose initial path
  const clr = (p) => Math.min(...OB.map((o) => Math.hypot(p[0] - o[0], p[1] - o[1]) - o[2]));
  function iterate() {
    const nb = band.map((p, i) => {
      if (i === 0 || i === band.length - 1) return p;
      const a = band[i - 1], b = band[i + 1], u = (q) => { const d = Math.hypot(q[0] - p[0], q[1] - p[1]) || 1e-9; return [(q[0] - p[0]) / d, (q[1] - p[1]) / d]; };
      const ua = u(a), ub = u(b); let f = [w.p.kc * (ua[0] + ub[0]), w.p.kc * (ua[1] + ub[1])];
      const r = clr(p);
      if (r < w.p.rho0) { const e = 1e-3, gx = (clr([p[0] + e, p[1]]) - clr([p[0] - e, p[1]])) / (2 * e), gy = (clr([p[0], p[1] + e]) - clr([p[0], p[1] - e])) / (2 * e);
        f = [f[0] + w.p.kr * (w.p.rho0 - r) * gx, f[1] + w.p.kr * (w.p.rho0 - r) * gy]; }
      const m = Math.hypot(f[0], f[1]); if (m > 0.2) f = [(f[0] * 0.2) / m, (f[1] * 0.2) / m];
      return [p[0] + f[0], p[1] + f[1]];
    });
    // keep bubbles overlapping: insert where a gap opens, delete where three overlap heavily
    const out = [nb[0]];
    for (let i = 1; i < nb.length; i++) {
      const a = out[out.length - 1], b = nb[i], d = Math.hypot(b[0] - a[0], b[1] - a[1]), ra = Math.max(0.15, clr(a)), rb = Math.max(0.15, clr(b));
      if (d > 0.6 * (ra + rb) && d > 0.3) out.push([(a[0] + b[0]) / 2, (a[1] + b[1]) / 2]);
      if (i < nb.length - 1 && i > 0) { const c = nb[i + 1]; if (Math.hypot(c[0] - a[0], c[1] - a[1]) < 0.5 * Math.max(0.15, clr(a)) && out.length < 200) continue; }
      out.push(b);
    }
    band = out.slice(0, 220);
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    view = KB.axes(g, [-1, 16], [-4.5, 5.5], { equal: true, nolabels: true });
    OB.forEach(([x, y, r]) => { ctx.fillStyle = c.faint; ctx.beginPath(); ctx.arc(view.X(x), view.Y(y), r * view.s, 0, 2 * Math.PI); ctx.fill();
      ctx.strokeStyle = c.grid; ctx.setLineDash([3, 3]); ctx.beginPath(); ctx.arc(view.X(x), view.Y(y), (r + w.p.rho0) * view.s, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]); });
    band.forEach((p) => { const r = Math.max(0.05, clr(p)); ctx.strokeStyle = "rgba(124,58,237,.25)"; ctx.lineWidth = 1; ctx.beginPath(); ctx.arc(view.X(p[0]), view.Y(p[1]), Math.min(r, 3) * view.s, 0, 2 * Math.PI); ctx.stroke(); });
    KB.path(ctx, view, band, c.line, 3);
    KB.dot(ctx, view, S[0], S[1], 6, c.green); KB.dot(ctx, view, G[0], G[1], 6, c.red);
    let len = 0; band.forEach((p, i) => { if (i) len += Math.hypot(p[0] - band[i - 1][0], p[1] - band[i - 1][1]); });
    const minc = Math.min(...band.map(clr));
    w.say(`<span style="color:#7c3aed">◯</span> bubbles (radius = clearance) · dashed = influence distance ρ₀ · ${band.length} bubbles · length ${len.toFixed(2)} m · closest approach ${minc.toFixed(2)} m`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") drag = OB.findIndex((o) => Math.hypot(x - o[0], y - o[1]) < o[2] + 0.2);
    else if (kind === "drag" && drag >= 0) { OB[drag][0] = x; OB[drag][1] = y; } else if (kind === "up") drag = -1;
  });
  reset();
  KB.loop(w, () => { iterate(); draw(); return true; });
});

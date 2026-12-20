/* Potential fields, Bug 2 and particle swarm optimisation (after PythonRobotics PathPlanning/PotentialFieldPlanning,
 * BugPlanning and ParticleSwarmOptimization).
 *   U(q) = ½ ζ ‖q − q_goal‖²  +  Σ_obstacles ½ η (1/ρ(q) − 1/ρ₀)²  (only where ρ ≤ ρ₀)
 * Gradient descent rolls downhill on U. Bug 2 walks the start-goal line and hugs obstacles it hits.
 * PSO lets a swarm search for low cost:  v ← ω v + c₁ r₁ (p_best − x) + c₂ r₂ (g_best − x).
 */
KB.register("potential-field", (el) => {
  const XR = [-1, 21], YR = [-6, 6], START = [0, 0], GOAL = [19, 0];
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "mode", label: "Planner", options: ["Gradient descent", "Bug 2", "Particle swarm"], value: "Gradient descent" },
      { k: "layout", label: "Obstacles", options: ["scattered", "U-shaped trap"], value: "scattered" },
      { k: "zeta", label: "Attraction ζ", min: 0.05, max: 3, step: 0.05, value: 1 },
      { k: "eta", label: "Repulsion η", min: 0, max: 200, step: 1, value: 60 },
      { k: "rho0", label: "Influence distance ρ₀ [m]", min: 0.2, max: 5, step: 0.1, value: 2 },
      { k: "go", button: "Run" },
    ],
    onChange: () => run(), onButton: () => run(),
  }, null);
  let route = [], swarm = null, anim, status = "";
  const obs = () => (w.p.layout === "scattered" ? [[5, 1, 1], [9, -1.5, 1.2], [13, 1.8, 1], [16, -2.8, 0.8]]
    : [[12, -3, 0.9], [12, -1.5, 0.9], [12, 0, 0.9], [12, 1.5, 0.9], [12, 3, 0.9], [10.5, 3, 0.9], [9, 3, 0.9], [10.5, -3, 0.9], [9, -3, 0.9]]);
  const rho = (q, o) => Math.hypot(q[0] - o[0], q[1] - o[1]) - o[2];
  function U(q) {
    let u = 0.5 * w.p.zeta * ((q[0] - GOAL[0]) ** 2 + (q[1] - GOAL[1]) ** 2);
    obs().forEach((o) => { const r = Math.max(rho(q, o), 0.05); if (r <= w.p.rho0) u += 0.5 * w.p.eta * (1 / r - 1 / w.p.rho0) ** 2; });
    return u;
  }
  const inside = (q) => obs().some((o) => rho(q, o) < 0);
  function gradient() {
    let q = START.slice(); const pts = [q.slice()];
    for (let k = 0; k < 2000; k++) {
      const e = 1e-3, gx = (U([q[0] + e, q[1]]) - U([q[0] - e, q[1]])) / (2 * e), gy = (U([q[0], q[1] + e]) - U([q[0], q[1] - e])) / (2 * e), n = Math.hypot(gx, gy);
      if (Math.hypot(q[0] - GOAL[0], q[1] - GOAL[1]) < 0.2) return [pts, "reached the goal"];
      if (n < 1e-3) return [pts, "stuck: gradient is zero (local minimum)"];
      q = [q[0] - (0.08 * gx) / n, q[1] - (0.08 * gy) / n]; pts.push(q.slice());
      if (k > 60) { const back = pts[pts.length - 40]; if (Math.hypot(q[0] - back[0], q[1] - back[1]) < 0.1) return [pts, "stuck: oscillating in a local minimum"]; }
    }
    return [pts, "gave up after 2000 steps"];
  }
  function bug2() {
    const pts = [START.slice()], step = 0.05, os = obs(); let q = START.slice(), mode = "line", hit = null, ob = null, ang = 0, travelled = 0;
    const lineDist = (p) => Math.abs(p[1] - START[1]);   // the m-line is y = 0 here
    for (let k = 0; k < 20000; k++) {
      if (Math.hypot(q[0] - GOAL[0], q[1] - GOAL[1]) < step) return [pts, "reached the goal"];
      if (mode === "line") {
        const n = [q[0] + step, q[1]], o = os.find((o) => rho(n, o) < 0.15);
        if (o) { mode = "follow"; ob = o; hit = q.slice(); ang = Math.atan2(q[1] - o[1], q[0] - o[0]); travelled = 0; } else q = n;
      } else {
        const R = ob[2] + 0.15; ang += step / R; travelled += step;
        q = [ob[0] + R * Math.cos(ang), ob[1] + R * Math.sin(ang)];
        const other = os.find((o) => o !== ob && rho(q, o) < 0.12);
        if (other) { ob = other; ang = Math.atan2(q[1] - other[1], q[0] - other[0]); }
        if (travelled > 0.3 && lineDist(q) < step && q[0] > hit[0] + 0.05) mode = "line";
        if (travelled > 2 * Math.PI * R * 3) return [pts, "no path"];
      }
      if (k % 2 === 0) pts.push(q.slice());
    }
    return [pts, "gave up"];
  }
  function run() {
    if (anim) anim.stop(); swarm = null;
    if (w.p.mode === "Particle swarm") {
      const r = KB.rng(4), N = 30;
      const cost = (q) => Math.hypot(q[0] - GOAL[0], q[1] - GOAL[1]) + (inside(q) ? 50 : 0) + (q[0] < XR[0] || q[0] > XR[1] || Math.abs(q[1]) > 6 ? 50 : 0);
      const P = Array.from({ length: N }, () => { const x = [START[0] + r.normal() * 0.5, START[1] + r.normal() * 0.5]; return { x, v: [r.normal(), r.normal()], b: x.slice(), bc: cost(x) }; });
      let gb = P.reduce((a, p) => (p.bc < a.bc ? p : a)).b.slice(), gbc = cost(gb), it = 0; route = [gb.slice()];
      swarm = { P, gb };
      anim = KB.loop(w, () => {
        P.forEach((p) => {
          for (let d = 0; d < 2; d++) { p.v[d] = 0.6 * p.v[d] + 1.4 * r() * (p.b[d] - p.x[d]) + 1.4 * r() * (gb[d] - p.x[d]); p.v[d] = Math.max(-1, Math.min(1, p.v[d])); }
          const nx = [p.x[0] + p.v[0], p.x[1] + p.v[1]];
          if (!inside(nx)) p.x = nx; else p.v = [-p.v[0] * 0.5, -p.v[1] * 0.5];
          const c = cost(p.x); if (c < p.bc) { p.bc = c; p.b = p.x.slice(); if (c < gbc) { gbc = c; gb = p.x.slice(); route.push(gb.slice()); } }
        });
        swarm.gb = gb; it++; status = `iteration ${it} · best distance to goal ${gbc.toFixed(2)} m`; draw();
        return it < 120 && gbc > 0.1;
      });
      return;
    }
    const [pts, st] = w.p.mode === "Bug 2" ? bug2() : gradient(); status = st;
    let k = 0; anim = KB.loop(w, () => { k += 8; route = pts.slice(0, k); draw(); return k < pts.length; });
  }
  let field = null, fieldKey = "";
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, XR, YR, { equal: true, nolabels: true });
    const key = [w.p.zeta, w.p.eta, w.p.rho0, w.p.layout, g.W].join();
    if (key !== fieldKey) {   // heat map of U, cached
      fieldKey = key; const nx = 110, ny = 60; field = { nx, ny, u: [] }; let mx = 0;
      for (let j = 0; j < ny; j++) for (let i = 0; i < nx; i++) { const q = [XR[0] + ((i + 0.5) / nx) * (XR[1] - XR[0]), YR[0] + ((j + 0.5) / ny) * (YR[1] - YR[0])]; const u = Math.log(1 + U(q)); field.u.push(u); mx = Math.max(mx, u); }
      field.mx = mx;
    }
    const cw = ((XR[1] - XR[0]) / field.nx) * v.s, ch = ((YR[1] - YR[0]) / field.ny) * v.s;
    if (w.p.mode !== "Bug 2") for (let j = 0; j < field.ny; j++) for (let i = 0; i < field.nx; i++) {
      const t = field.u[j * field.nx + i] / field.mx;
      ctx.fillStyle = `hsla(${200 - 200 * t}, 75%, 55%, ${0.12 + 0.35 * t})`;
      ctx.fillRect(v.X(XR[0]) + i * cw, v.Y(YR[0]) - (j + 1) * ch, cw + 0.5, ch + 0.5);
    }
    if (w.p.mode === "Bug 2") KB.path(ctx, v, [START, GOAL], c.faint, 1, [4, 4]);
    obs().forEach(([x, y, r]) => { ctx.fillStyle = c.fg; ctx.beginPath(); ctx.arc(v.X(x), v.Y(y), r * v.s, 0, 2 * Math.PI); ctx.fill(); });
    if (swarm) swarm.P.forEach((p) => KB.dot(ctx, v, p.x[0], p.x[1], 3, c.acc));
    KB.path(ctx, v, route, c.line, 2.5);
    KB.dot(ctx, v, START[0], START[1], 6, c.green); KB.dot(ctx, v, GOAL[0], GOAL[1], 6, c.red);
    w.say(`${w.p.mode}${w.p.mode === "Bug 2" ? " (dashed = the m-line from start to goal)" : w.p.mode === "Particle swarm" ? " (violet = particles, blue = best-so-far trail)" : " (colour = potential U, red is high)"} · ${status}`);
  }
  run();
});

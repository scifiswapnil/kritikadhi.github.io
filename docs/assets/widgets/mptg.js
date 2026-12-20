/* Model predictive trajectory generation and state lattice primitives (after PythonRobotics
 * PathPlanning/ModelPredictiveTrajectoryGenerator and StateLatticePlanner).
 * The car follows a curvature profile κ(s), a quadratic through (0, κ₀), (s_f/2, κ₁), (s_f, κ₂). Integrate
 *   x' = cos θ,  y' = sin θ,  θ' = κ(s)
 * and adjust p = [κ₁, κ₂, s_f] with Newton steps  p ← p − J⁻¹ r  until the end pose r = q(s_f) − q_target is zero.
 */
KB.register("mptg", (el) => {
  const w = KB.ui(el, {
    height: 330,
    caption: "Drag the red target pose. Faint curves are the Newton iterations; the blue one is the final trajectory.",
    controls: [
      { k: "mode", label: "Show", options: ["One target (Newton iterations)", "State lattice fan"], value: "One target (Newton iterations)" },
      { k: "th", label: "Target heading [deg]", min: -90, max: 90, step: 5, value: 30 },
      { k: "k0", label: "Start curvature κ₀ [1/m]", min: -0.3, max: 0.3, step: 0.01, value: 0 },
    ],
  }, draw);
  let tgt = [10, 4], view, drag = false;
  function integrate(p, k0, n = 60) {
    const [k1, k2, sf] = p, pts = [[0, 0]]; let x = 0, y = 0, th = 0; const ds = sf / n;
    // quadratic through three knots (Lagrange form)
    const kap = (s) => { const a = 0, b = sf / 2, c = sf; return k0 * ((s - b) * (s - c)) / ((a - b) * (a - c)) + k1 * ((s - a) * (s - c)) / ((b - a) * (b - c)) + k2 * ((s - a) * (s - b)) / ((c - a) * (c - b)); };
    for (let i = 0; i < n; i++) { const s = (i + 0.5) * ds, k = kap(s); x += Math.cos(th + (k * ds) / 2) * ds; y += Math.sin(th + (k * ds) / 2) * ds; th += k * ds; pts.push([x, y]); }
    return { pts, end: [x, y, th], kap };
  }
  function optimise(target, k0) {
    let p = [0, 0, Math.hypot(target[0], target[1]) * 1.1]; const hist = [];
    for (let it = 0; it < 30; it++) {
      const r0 = integrate(p, k0), res = [r0.end[0] - target[0], r0.end[1] - target[1], KB.wrap(r0.end[2] - target[2])]; hist.push(r0.pts);
      const err = Math.hypot(...res); if (err < 1e-3) return { p, hist, err, ok: true };
      const J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], h = [1e-4, 1e-4, 1e-3];
      for (let j = 0; j < 3; j++) { const q = p.slice(); q[j] += h[j]; const e = integrate(q, k0).end; [e[0] - target[0], e[1] - target[1], KB.wrap(e[2] - target[2])].forEach((v, i) => (J[i][j] = (v - res[i]) / h[j])); }
      const dp = KB.M.flat(KB.M.mul(KB.M.inv(J), KB.M.col(res)));
      let a = 1; for (let ls = 0; ls < 8; ls++) { const q = p.map((v, i) => v - a * dp[i]); if (q[2] > 0.5) { const e = integrate(q, k0).end; if (Math.hypot(e[0] - target[0], e[1] - target[1], KB.wrap(e[2] - target[2])) < err) { p = q; break; } } a /= 2; }
      if (a < 1 / 128) return { p, hist, err, ok: false };
    }
    const e = integrate(p, k0).end; return { p, hist, err: Math.hypot(e[0] - target[0], e[1] - target[1], KB.wrap(e[2] - target[2])), ok: false };
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g, k0 = w.p.k0;
    view = KB.axes(g, [-1, 16], [-7, 7], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    KB.pose(ctx, view, 0, 0, 0, c.green, 13);
    if (w.p.mode === "State lattice fan") {
      let ok = 0, n = 0;
      for (const x of [6, 10, 14]) for (const y of [-5, -2.5, 0, 2.5, 5]) for (const th of [-0.5, 0, 0.5]) {
        if (Math.abs(y) > x * 0.6) continue; n++;
        const r = optimise([x, y, th], k0); if (r.ok) { ok++; KB.path(ctx, view, integrate(r.p, k0).pts, c.line, 1.4); KB.pose(ctx, view, x, y, th, c.acc, 6, false); }
      }
      w.say(`${ok} of ${n} lattice end poses reached exactly: each blue curve is a motion primitive a lattice planner can chain together`);
      return;
    }
    const target = [tgt[0], tgt[1], (w.p.th * Math.PI) / 180], r = optimise(target, k0);
    r.hist.forEach((pts) => KB.path(ctx, view, pts, "rgba(124,58,237,.3)", 1));
    const fin = integrate(r.p, k0); KB.path(ctx, view, fin.pts, r.ok ? c.line : c.amber, 3);
    KB.pose(ctx, view, target[0], target[1], target[2], c.red, 13);
    w.say(`${r.ok ? "converged" : "<b>did not converge</b> (target too sharp for a quadratic curvature profile)"} in ${r.hist.length} Newton iterations · ` +
      `κ₁ = ${r.p[0].toFixed(3)}, κ₂ = ${r.p[1].toFixed(3)} 1/m, length ${r.p[2].toFixed(2)} m · end error ${r.err.toExponential(1)}`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") drag = Math.hypot(x - tgt[0], y - tgt[1]) < 1.2;
    else if (kind === "drag" && drag && x > 1) { tgt = [x, y]; draw(); } else if (kind === "up") drag = false;
  });
});

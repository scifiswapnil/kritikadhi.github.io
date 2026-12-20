/* Clothoid (Euler spiral) between two poses (after PythonRobotics PathPlanning/ClothoidPath).
 * Curvature changes linearly with arc length, so heading is quadratic:
 *   κ(s) = κ₀ + c s,   θ(s) = θ₀ + κ₀ s + ½ c s²,   x(s) = ∫ cos θ,  y(s) = ∫ sin θ
 * Find κ₀, c and the length L so the curve ends at the goal position with the goal heading (Newton's method).
 */
KB.register("clothoid", (el) => {
  const w = KB.ui(el, {
    height: 320,
    caption: "Drag the red goal; the inset shows curvature along the curve (a straight line for a clothoid).",
    controls: [
      { k: "th0", label: "Start heading [deg]", min: -90, max: 90, step: 5, value: 0 },
      { k: "th1", label: "Goal heading [deg]", min: -180, max: 180, step: 5, value: 90 },
    ],
  }, draw);
  let G = [8, 5], view, drag = false;
  function integ(p, th0, n = 80) { const [k0, c, L] = p; let x = 0, y = 0; const pts = [[0, 0]], ds = L / n;
    for (let i = 0; i < n; i++) { const s = (i + 0.5) * ds, th = th0 + k0 * s + 0.5 * c * s * s; x += Math.cos(th) * ds; y += Math.sin(th) * ds; pts.push([x, y]); }
    return { pts, end: [x, y, th0 + k0 * L + 0.5 * c * L * L] }; }
  function solve(th0, th1) {
    const D = Math.hypot(G[0], G[1]); let best = null;
    for (const L0 of [D, 1.5 * D, 2.2 * D]) {   // a few starting lengths, keep the best converged one
      let p = [0, 0, L0];
      for (let it = 0; it < 40; it++) {
        const e = integ(p, th0).end, r = [e[0] - G[0], e[1] - G[1], e[2] - th1], err = Math.hypot(...r);
        if (err < 1e-6) break;
        const J = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], h = [1e-5, 1e-6, 1e-4];
        for (let j = 0; j < 3; j++) { const q = p.slice(); q[j] += h[j]; const f = integ(q, th0).end; [f[0] - G[0], f[1] - G[1], f[2] - th1].forEach((v, i) => (J[i][j] = (v - r[i]) / h[j])); }
        const dp = KB.M.flat(KB.M.mul(KB.M.inv(J), KB.M.col(r))); let a = 1;
        while (a > 1e-3) { const q = p.map((v, i) => v - a * dp[i]); if (q[2] > 0.1) { const f = integ(q, th0).end; if (Math.hypot(f[0] - G[0], f[1] - G[1], f[2] - th1) < err) { p = q; break; } } a /= 2; }
        if (a <= 1e-3) break;
      }
      const e = integ(p, th0).end, err = Math.hypot(e[0] - G[0], e[1] - G[1], e[2] - th1);
      if (err < 1e-3 && (!best || p[2] < best.p[2])) best = { p, err };
    }
    return best;
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g, th0 = (w.p.th0 * Math.PI) / 180, th1 = (w.p.th1 * Math.PI) / 180;
    view = KB.axes(g, [-3, 12], [-6, 9], { equal: true, nolabels: true, width: W * 0.7 });
    const sol = solve(th0, th1);
    if (sol) KB.path(ctx, view, integ(sol.p, th0).pts, c.line, 3);
    KB.pose(ctx, view, 0, 0, th0, c.green, 13); KB.pose(ctx, view, G[0], G[1], th1, c.red, 13);
    const x0 = W * 0.72, pv = KB.view({ x: x0 + 10, y: 24, w: W - x0 - 20, h: H - 60 }, [0, sol ? sol.p[2] : 1], [-1, 1]);
    ctx.strokeStyle = c.grid; ctx.strokeRect(pv.box.x, pv.box.y, pv.box.w, pv.box.h); KB.path(ctx, pv, [[0, 0], [pv.xr[1], 0]], c.grid, 1);
    ctx.fillStyle = c.muted; ctx.fillText("curvature κ(s) vs arc length", pv.box.x, 14);
    if (sol) { const [k0, cc, L] = sol.p, kmax = Math.max(Math.abs(k0), Math.abs(k0 + cc * L), 0.05);
      const pv2 = KB.view(pv.box, [0, L], [-kmax * 1.2, kmax * 1.2]); KB.path(ctx, pv2, [[0, k0], [L, k0 + cc * L]], c.acc, 2.5);
      w.say(`κ₀ = ${k0.toFixed(3)} 1/m, sharpness c = ${cc.toFixed(4)} 1/m², length ${L.toFixed(2)} m · curvature goes from ${k0.toFixed(3)} to ${(k0 + cc * L).toFixed(3)} 1/m in a straight line, so the steering wheel turns at a constant rate`); }
    else w.say("no single clothoid joins these poses from the starting guesses; try a gentler goal heading");
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") drag = Math.hypot(x - G[0], y - G[1]) < 1.2; else if (kind === "drag" && drag) { G = [x, y]; draw(); } else if (kind === "up") drag = false;
  });
});

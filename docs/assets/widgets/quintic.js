/* Quintic polynomial trajectory (after PythonRobotics PathPlanning/QuinticPolynomialsPlanner).
 *   x(t) = a0 + a1 t + a2 t² + a3 t³ + a4 t⁴ + a5 t⁵
 * Six coefficients, six boundary conditions: position, velocity and acceleration at t = 0 and t = T.
 */
KB.register("quintic", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "T", label: "Duration T [s]", min: 0.5, max: 10, step: 0.1, value: 4 },
      { k: "xf", label: "Final position x(T) [m]", min: -10, max: 30, step: 0.5, value: 10 },
      { k: "v0", label: "Start velocity [m/s]", min: -5, max: 10, step: 0.1, value: 0 },
      { k: "vf", label: "Final velocity [m/s]", min: -5, max: 10, step: 0.1, value: 0 },
      { k: "a0", label: "Start acceleration [m/s²]", min: -5, max: 5, step: 0.1, value: 0 },
      { k: "amax", label: "Acceleration limit [m/s²]", min: 0.5, max: 10, step: 0.1, value: 3 },
      { k: "auto", button: "Shortest T within the limit" },
    ],
    onButton: () => {
      for (let T = 0.5; T <= 10; T += 0.05) { if (peak(coef(T), T).a <= w.p.amax) { w.set("T", +T.toFixed(1)); break; } }
      draw();
    },
  }, draw);
  function coef(T) {
    const x0 = 0, { v0, a0, xf, vf } = w.p, af = 0;
    const a = [x0, v0, a0 / 2];
    // solve the 3x3 system for a3, a4, a5
    const A = [[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]];
    const b = [xf - a[0] - a[1] * T - a[2] * T * T, vf - a[1] - 2 * a[2] * T, af - 2 * a[2]];
    const s = KB.M.flat(KB.M.mul(KB.M.inv(A), KB.M.col(b)));
    return [...a, ...s];
  }
  const ev = (c, t) => ({
    x: c[0] + c[1] * t + c[2] * t ** 2 + c[3] * t ** 3 + c[4] * t ** 4 + c[5] * t ** 5,
    v: c[1] + 2 * c[2] * t + 3 * c[3] * t ** 2 + 4 * c[4] * t ** 3 + 5 * c[5] * t ** 4,
    a: 2 * c[2] + 6 * c[3] * t + 12 * c[4] * t ** 2 + 20 * c[5] * t ** 3,
    j: 6 * c[3] + 24 * c[4] * t + 60 * c[5] * t ** 2,
  });
  function peak(c, T) { const p = { v: 0, a: 0, j: 0 }; for (let t = 0; t <= T; t += T / 200) { const e = ev(c, t); p.v = Math.max(p.v, Math.abs(e.v)); p.a = Math.max(p.a, Math.abs(e.a)); p.j = Math.max(p.j, Math.abs(e.j)); } return p; }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g, T = w.p.T, C = coef(T);
    const S = []; for (let k = 0; k <= 200; k++) { const t = (T * k) / 200; S.push({ t, ...ev(C, t) }); }
    const rows = [["x", "position [m]", c.line], ["v", "velocity [m/s]", c.acc], ["a", "acceleration [m/s²]", c.amber], ["j", "jerk [m/s³]", c.pink]];
    const rh = (H - 10) / 4;
    rows.forEach(([k, lab, col], r) => {
      const vals = S.map((s) => s[k]); let lo = Math.min(0, ...vals), hi = Math.max(0, ...vals); if (hi - lo < 1e-6) { hi += 1; lo -= 1; }
      if (k === "a") { lo = Math.min(lo, -w.p.amax * 1.1); hi = Math.max(hi, w.p.amax * 1.1); }
      const v = KB.view({ x: 50, y: 5 + r * rh + 4, w: W - 60, h: rh - 12 }, [0, T], [lo, hi]);
      ctx.strokeStyle = c.grid; ctx.strokeRect(v.box.x, v.box.y, v.box.w, v.box.h);
      KB.path(ctx, v, [[0, 0], [T, 0]], c.faint, 1, [3, 3]);
      if (k === "a") { KB.path(ctx, v, [[0, w.p.amax], [T, w.p.amax]], c.red, 1, [5, 4]); KB.path(ctx, v, [[0, -w.p.amax], [T, -w.p.amax]], c.red, 1, [5, 4]); }
      KB.path(ctx, v, S.map((s) => [s.t, s[k]]), col, 2.2);
      ctx.fillStyle = c.muted; ctx.fillText(lab, v.box.x + 4, v.box.y + 11);
      ctx.fillText(hi.toFixed(1), 4, v.box.y + 9); ctx.fillText(lo.toFixed(1), 4, v.box.y + v.box.h);
    });
    const p = peak(C, T); let J = 0; S.forEach((s, i) => { if (i) J += s.j ** 2 * (T / 200); });
    w.say(`peak |v| ${p.v.toFixed(2)} m/s · peak |a| ${p.a.toFixed(2)} m/s² ${p.a > w.p.amax ? "<b style='color:#ef4444'>over the limit</b>" : "within limit"} · ` +
      `peak |jerk| ${p.j.toFixed(2)} m/s³ · ∫jerk² dt = ${J.toFixed(1)}`);
  }
});

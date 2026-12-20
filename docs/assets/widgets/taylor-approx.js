/* Derivative as the slope of the tangent, and the Taylor polynomial as "zoomed-in" approximation.
 *   f(x0 + h) ≈ f(x0) + f'(x0) h + f''(x0) h²/2 + f'''(x0) h³/6
 * Order 1 is exactly the linearisation an extended Kalman filter uses.
 */
KB.register("taylor-approx", (el) => {
  const F = {
    "sin x": [(x) => Math.sin(x), (x) => Math.cos(x), (x) => -Math.sin(x), (x) => -Math.cos(x)],
    "e^x": [Math.exp, Math.exp, Math.exp, Math.exp],
    "x² / 2": [(x) => x * x / 2, (x) => x, () => 1, () => 0],
    "range = √(x² + 1)": [(x) => Math.sqrt(x * x + 1), (x) => x / Math.sqrt(x * x + 1), (x) => Math.pow(x * x + 1, -1.5), (x) => -3 * x * Math.pow(x * x + 1, -2.5)],
    "atan x (bearing)": [Math.atan, (x) => 1 / (1 + x * x), (x) => -2 * x / (1 + x * x) ** 2, (x) => (6 * x * x - 2) / (1 + x * x) ** 3],
  };
  const w = KB.ui(el, {
    height: 300,
    caption: "Slide x₀ to move the expansion point. Order 1 is the tangent line (the linearisation); higher orders hug the curve further away.",
    controls: [
      { k: "f", label: "Function", options: Object.keys(F), value: "sin x" },
      { k: "x0", label: "x₀", min: -3, max: 3, step: 0.05, value: 0.8 },
      { k: "n", label: "Taylor order", min: 0, max: 3, step: 1, value: 1 },
      { k: "h", label: "step h for (f(x₀+h) − f(x₀))/h", min: 0.05, max: 2, step: 0.05, value: 1 },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const f = F[w.p.f], x0 = w.p.x0, n = w.p.n, h = w.p.h;
    const xs = []; for (let i = 0; i <= 300; i++) xs.push(-4 + (8 * i) / 300);
    const ys = xs.map(f[0]);
    let lo = Math.min(...ys), hi = Math.max(...ys); if (hi - lo < 1) { lo -= 0.5; hi += 0.5; }
    lo = Math.max(lo, -6); hi = Math.min(hi, 8); const pad = (hi - lo) * 0.15;
    const v = KB.axes(g, [-4, 4], [lo - pad, hi + pad], { xlabel: "x", ylabel: "f(x)" });
    ctx.save(); ctx.beginPath(); ctx.rect(v.box.x, v.box.y, v.box.w, v.box.h); ctx.clip();
    KB.path(ctx, v, xs.map((x, i) => [x, ys[i]]), c.line, 2.5);
    const d = f.map((fn) => fn(x0)), fact = [1, 1, 2, 6];
    const T = (x) => { let s = 0; for (let k = 0; k <= n; k++) s += (d[k] * (x - x0) ** k) / fact[k]; return s; };
    KB.path(ctx, v, xs.map((x) => [x, T(x)]), c.acc, 2, [6, 4]);
    // secant
    const y0 = d[0], y1 = f[0](x0 + h), sl = (y1 - y0) / h;
    KB.path(ctx, v, [[x0 - 4, y0 - 4 * sl], [x0 + 4, y0 + 4 * sl]], c.amber, 1);
    KB.dot(ctx, v, x0 + h, y1, 4, c.amber);
    ctx.restore();
    KB.dot(ctx, v, x0, y0, 5, c.fg);
    const err = Math.abs(f[0](x0 + 0.5) - T(x0 + 0.5));
    w.say(`f(x₀) = ${y0.toFixed(3)} · exact slope f′(x₀) = <b>${d[1].toFixed(3)}</b> · secant slope with h = ${h.toFixed(2)}: ${sl.toFixed(3)} (amber; shrink h and it approaches f′) · ` +
      `order-${n} error 0.5 away from x₀: ${err.toExponential(1)}`);
  }
});

/* Smooth curves through (or near) control points (after PythonRobotics PathPlanning/CubicSpline, BSplinePath,
 * BezierPath and Catmull_RomSplinePath). Drag the points.
 *   Bézier:      B(t) = Σ C(n,i) (1−t)^{n−i} t^i P_i               (passes through the ends only)
 *   Cubic spline: piecewise cubics with continuous 1st and 2nd derivatives, through every point
 *   Catmull-Rom:  each piece uses 4 neighbouring points, tangent at P_i ∝ P_{i+1} − P_{i−1}
 *   B-spline:     piecewise cubics with basis functions; stays near the points, never through them
 * The comb shows curvature κ = (x'y'' − y'x'') / (x'² + y'²)^{3/2}: how hard you would have to steer.
 */
KB.register("splines", (el) => {
  const w = KB.ui(el, {
    height: 340,
    caption: "Drag the control points.",
    controls: [
      { k: "type", label: "Curve", options: ["Cubic spline", "Catmull-Rom", "B-spline", "Bézier"], value: "Cubic spline" },
      { k: "comb", check: true, label: "Show curvature comb", value: true },
      { k: "poly", check: true, label: "Show control polygon", value: true },
    ],
  }, draw);
  let P = [[0, 0], [2, 3], [5, 3.5], [7, 0.5], [10, 1], [12, 4]], view, drag = -1;
  function cubicSpline1D(t, y) {   // natural cubic spline, returns f(s)
    const n = t.length, h = [], al = [0], l = [1], mu = [0], z = [0], c = new Array(n).fill(0), b = [], d = [];
    for (let i = 0; i < n - 1; i++) h.push(t[i + 1] - t[i]);
    for (let i = 1; i < n - 1; i++) al.push((3 / h[i]) * (y[i + 1] - y[i]) - (3 / h[i - 1]) * (y[i] - y[i - 1]));
    for (let i = 1; i < n - 1; i++) { l.push(2 * (t[i + 1] - t[i - 1]) - h[i - 1] * mu[i - 1]); mu.push(h[i] / l[i]); z.push((al[i] - h[i - 1] * z[i - 1]) / l[i]); }
    for (let j = n - 2; j >= 0; j--) { c[j] = (z[j] ?? 0) - (mu[j] ?? 0) * c[j + 1]; b[j] = (y[j + 1] - y[j]) / h[j] - (h[j] * (c[j + 1] + 2 * c[j])) / 3; d[j] = (c[j + 1] - c[j]) / (3 * h[j]); }
    return (s) => { let i = Math.min(n - 2, Math.max(0, t.findIndex((x, k) => k < n - 1 && s <= t[k + 1]))); if (i < 0) i = n - 2; const dx = s - t[i]; return y[i] + b[i] * dx + c[i] * dx * dx + d[i] * dx ** 3; };
  }
  function curve() {
    const n = P.length, out = [], type = w.p.type;
    if (type === "Bézier") {
      for (let k = 0; k <= 300; k++) { const t = k / 300; let Q = P.map((p) => p.slice()); while (Q.length > 1) Q = Q.slice(1).map((q, i) => [Q[i][0] * (1 - t) + q[0] * t, Q[i][1] * (1 - t) + q[1] * t]); out.push(Q[0]); }
    } else if (type === "Cubic spline") {
      const s = [0]; for (let i = 1; i < n; i++) s.push(s[i - 1] + Math.hypot(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]));
      const fx = cubicSpline1D(s, P.map((p) => p[0])), fy = cubicSpline1D(s, P.map((p) => p[1]));
      for (let k = 0; k <= 300; k++) { const u = (s[n - 1] * k) / 300; out.push([fx(u), fy(u)]); }
    } else if (type === "Catmull-Rom") {
      const Q = [[2 * P[0][0] - P[1][0], 2 * P[0][1] - P[1][1]], ...P, [2 * P[n - 1][0] - P[n - 2][0], 2 * P[n - 1][1] - P[n - 2][1]]];
      for (let i = 1; i < Q.length - 2; i++) for (let k = 0; k < 60; k++) { const t = k / 60, t2 = t * t, t3 = t2 * t;
        out.push([0, 1].map((d) => 0.5 * (2 * Q[i][d] + (-Q[i - 1][d] + Q[i + 1][d]) * t + (2 * Q[i - 1][d] - 5 * Q[i][d] + 4 * Q[i + 1][d] - Q[i + 2][d]) * t2 + (-Q[i - 1][d] + 3 * Q[i][d] - 3 * Q[i + 1][d] + Q[i + 2][d]) * t3))); }
      out.push(P[n - 1].slice());
    } else {   // uniform cubic B-spline, clamped by tripling the end points
      const Q = [P[0], P[0], ...P, P[n - 1], P[n - 1]];
      for (let i = 0; i < Q.length - 3; i++) for (let k = 0; k <= 50; k++) { const t = k / 50, b = [(1 - t) ** 3 / 6, (3 * t ** 3 - 6 * t * t + 4) / 6, (-3 * t ** 3 + 3 * t * t + 3 * t + 1) / 6, t ** 3 / 6];
        out.push([0, 1].map((d) => b[0] * Q[i][d] + b[1] * Q[i + 1][d] + b[2] * Q[i + 2][d] + b[3] * Q[i + 3][d])); }
    }
    return out;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    view = KB.axes(g, [-1, 13], [-2, 6], { equal: true, nolabels: true });
    const C = curve(); let kmax = 0, len = 0;
    const kap = C.map((p, i) => {
      if (i === 0 || i === C.length - 1) return 0;
      const a = C[i - 1], b = C[i + 1], dx = (b[0] - a[0]) / 2, dy = (b[1] - a[1]) / 2, ddx = b[0] - 2 * p[0] + a[0], ddy = b[1] - 2 * p[1] + a[1];
      const k = (dx * ddy - dy * ddx) / Math.pow(dx * dx + dy * dy, 1.5 || 1); return isFinite(k) ? k : 0;
    });
    C.forEach((p, i) => { if (i) len += Math.hypot(p[0] - C[i - 1][0], p[1] - C[i - 1][1]); if (i > 2 && i < C.length - 3) kmax = Math.max(kmax, Math.abs(kap[i])); });
    if (w.p.poly) KB.path(ctx, view, P, c.faint, 1, [4, 4]);
    if (w.p.comb) { ctx.strokeStyle = "rgba(236,72,153,.5)"; ctx.lineWidth = 1; ctx.beginPath(); const tip = [];
      C.forEach((p, i) => { if (i % 3 || i === 0 || i === C.length - 1) return; const a = C[i - 1], b = C[i + 1], L = Math.hypot(b[0] - a[0], b[1] - a[1]) || 1, nx = -(b[1] - a[1]) / L, ny = (b[0] - a[0]) / L, s = -kap[i] * 1.2;
        const q = [p[0] + nx * s, p[1] + ny * s]; ctx.moveTo(view.X(p[0]), view.Y(p[1])); ctx.lineTo(view.X(q[0]), view.Y(q[1])); tip.push(q); });
      ctx.stroke(); KB.path(ctx, view, tip, "rgba(236,72,153,.8)", 1); }
    KB.path(ctx, view, C, c.line, 2.6);
    P.forEach((p, i) => { KB.dot(ctx, view, p[0], p[1], 6, c.acc); KB.dot(ctx, view, p[0], p[1], 6, c.card === "#ffffff" ? "#fff" : c.card, true); });
    const through = { "Cubic spline": "through every point, C² smooth", "Catmull-Rom": "through every point, C¹ smooth, local", "B-spline": "near the points, C² smooth, local", "Bézier": "through the end points only, one global polynomial" }[w.p.type];
    w.say(`${w.p.type}: ${through} · length ${len.toFixed(2)} m · max curvature ${kmax.toFixed(2)} 1/m (min turning radius ${(1 / Math.max(kmax, 1e-6)).toFixed(2)} m)`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") { drag = P.findIndex((p) => Math.hypot(p[0] - x, p[1] - y) < 0.6); }
    else if (kind === "drag" && drag >= 0) { P[drag] = [x, y]; draw(); }
    else if (kind === "up") drag = -1;
  });
});

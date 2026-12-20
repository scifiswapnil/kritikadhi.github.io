/* Lidar object fitting (after PythonRobotics Mapping/kmeans_clustering, circle_fitting, rectangle_fitting).
 * 1. k-means: assign each point to the nearest centre, move each centre to the mean of its points, repeat.
 * 2. circle fit: least squares on  x² + y² + D x + E y + F = 0  (a linear problem).
 * 3. rectangle fit (L-shape): try every heading θ, project points on the two box axes, keep the θ whose
 *    points sit closest to the box edges (the "closeness" criterion).
 */
KB.register("lidar-fitting", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "k", label: "Number of clusters k", min: 1, max: 6, step: 1, value: 3 },
      { k: "yaw", label: "Car heading [deg]", min: -90, max: 90, step: 1, value: 75 },
      { k: "noise", label: "Range noise σ [m]", min: 0, max: 0.2, step: 0.01, value: 0.03 },
      { k: "fit", label: "Fit to each cluster", options: ["rectangle", "circle", "none"], value: "rectangle" },
      { k: "step", button: "One k-means step" },
      { k: "solve", button: "Run k-means" },
      { k: "reset", button: "Reset centres" },
    ],
    onChange: () => reset(),
    onButton: (b) => { if (b === "step") km(); else if (b === "solve") for (let i = 0; i < 30; i++) km(); else reset(); draw(); },
  }, draw);
  let pts, cent, lab, iters;
  function scene() {
    const a = w.p.yaw * Math.PI / 180, objs = [];
    const box = (cx, cy, L, W, th) => { const c = Math.cos(th), s = Math.sin(th), h = [[L / 2, W / 2], [-L / 2, W / 2], [-L / 2, -W / 2], [L / 2, -W / 2]];
      const P = h.map(([x, y]) => [cx + c * x - s * y, cy + s * x + c * y]); return P.map((p, i) => [p, P[(i + 1) % 4]]); };
    objs.push(...box(7, 4, 4.5, 1.8, a), ...box(-6, 6, 4.2, 1.8, 0.2));
    return { segs: objs, circ: [[1, 9, 0.6]] };
  }
  function reset() {
    const { segs, circ } = scene(), r = KB.rng(6); pts = [];
    for (let k = 0; k < 360; k += 0.75) {
      const t = k * Math.PI / 180, dx = Math.cos(t), dy = Math.sin(t); let best = 30;
      segs.forEach(([p, q]) => { const ex = q[0] - p[0], ey = q[1] - p[1], den = dx * ey - dy * ex; if (Math.abs(den) < 1e-9) return;
        const tt = (p[0] * ey - p[1] * ex) / den, u = (p[0] * dy - p[1] * dx) / den; if (tt > 0 && u >= 0 && u <= 1) best = Math.min(best, tt); });
      circ.forEach(([cx, cy, rr]) => { const b = dx * cx + dy * cy, cc = cx * cx + cy * cy - rr * rr, disc = b * b - cc; if (disc >= 0) { const tt = b - Math.sqrt(disc); if (tt > 0) best = Math.min(best, tt); } });
      if (best < 30) { const d = best + w.p.noise * r.normal(); pts.push([d * dx, d * dy]); }
    }
    cent = []; for (let i = 0; i < w.p.k; i++) cent.push(pts[Math.floor((i * pts.length) / w.p.k + pts.length / (2 * w.p.k))].slice());
    assign(); iters = 0;
  }
  function assign() { lab = pts.map((p) => { let b = 0, bd = Infinity; cent.forEach((c, i) => { const d = (c[0] - p[0]) ** 2 + (c[1] - p[1]) ** 2; if (d < bd) { bd = d; b = i; } }); return b; }); }
  function km() { cent = cent.map((c, i) => { const m = pts.filter((_, j) => lab[j] === i); return m.length ? [m.reduce((s, p) => s + p[0], 0) / m.length, m.reduce((s, p) => s + p[1], 0) / m.length] : c; }); assign(); iters++; }
  function fitCircle(P) {
    // least squares for [D, E, F] in x² + y² + D x + E y + F = 0
    const A = [[0, 0, 0], [0, 0, 0], [0, 0, 0]], b = [0, 0, 0];
    P.forEach(([x, y]) => { const row = [x, y, 1], rhs = -(x * x + y * y); for (let i = 0; i < 3; i++) { b[i] += row[i] * rhs; for (let j = 0; j < 3; j++) A[i][j] += row[i] * row[j]; } });
    const s = KB.M.flat(KB.M.mul(KB.M.inv(A), KB.M.col(b))), cx = -s[0] / 2, cy = -s[1] / 2;
    return [cx, cy, Math.sqrt(Math.max(0, cx * cx + cy * cy - s[2]))];
  }
  function fitRect(P) {
    let best = null;
    for (let d = 0; d < 90; d += 1) {
      const t = d * Math.PI / 180, e1 = [Math.cos(t), Math.sin(t)], e2 = [-Math.sin(t), Math.cos(t)];
      const c1 = P.map((p) => p[0] * e1[0] + p[1] * e1[1]), c2 = P.map((p) => p[0] * e2[0] + p[1] * e2[1]);
      const [a1, b1, a2, b2] = [Math.min(...c1), Math.max(...c1), Math.min(...c2), Math.max(...c2)];
      let score = 0;
      c1.forEach((v, i) => { const d1 = Math.min(v - a1, b1 - v), d2 = Math.min(c2[i] - a2, b2 - c2[i]); score += 1 / Math.max(Math.min(d1, d2), 0.01); });
      if (!best || score > best.score) best = { score, e1, e2, a1, b1, a2, b2, deg: d };
    }
    const { e1, e2, a1, b1, a2, b2 } = best;
    best.corners = [[a1, a2], [b1, a2], [b1, b2], [a1, b2]].map(([u, v]) => [u * e1[0] + v * e2[0], u * e1[1] + v * e2[1]]);
    return best;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-12, 12], [-3, 12], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    const pal = [c.line, c.acc, c.amber, c.green, c.pink, c.red];
    KB.pose(ctx, v, 0, 0, Math.PI / 2, c.fg, 9); ctx.fillStyle = c.muted; ctx.fillText("lidar", v.X(0) + 8, v.Y(0) + 12);
    pts.forEach((p, i) => KB.dot(ctx, v, p[0], p[1], 2, pal[lab[i] % 6]));
    let txt = "";
    cent.forEach((ce, i) => {
      const P = pts.filter((_, j) => lab[j] === i);
      ctx.strokeStyle = pal[i % 6]; ctx.lineWidth = 2; const X = v.X(ce[0]), Y = v.Y(ce[1]);
      ctx.beginPath(); ctx.moveTo(X - 6, Y - 6); ctx.lineTo(X + 6, Y + 6); ctx.moveTo(X + 6, Y - 6); ctx.lineTo(X - 6, Y + 6); ctx.stroke();
      if (P.length < 4 || w.p.fit === "none") return;
      if (w.p.fit === "circle") { const [cx, cy, r] = fitCircle(P); if (r < 15) { ctx.beginPath(); ctx.arc(v.X(cx), v.Y(cy), r * v.s, 0, 2 * Math.PI); ctx.stroke(); txt += ` · cluster ${i + 1}: r = ${r.toFixed(2)} m`; } }
      else { const R = fitRect(P); KB.path(ctx, v, [...R.corners, R.corners[0]], pal[i % 6], 2); txt += ` · cluster ${i + 1}: ${(R.b1 - R.a1).toFixed(1)} × ${(R.b2 - R.a2).toFixed(1)} m at ${R.deg}°`; }
    });
    w.say(`✕ cluster centres · k-means iterations ${iters}${txt}`);
  }
  reset();
});

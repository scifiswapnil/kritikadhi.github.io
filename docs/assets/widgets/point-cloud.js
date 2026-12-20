/* Point cloud sampling and normal estimation (after PythonRobotics Mapping/point_cloud_sampling and
 * Mapping/normal_vector_estimation), drawn in 2D so every point is visible.
 * Normal at a point: the eigenvector with the smallest eigenvalue of the covariance of its k nearest neighbours,
 *   C = (1/k) Σ (pᵢ − p̄)(pᵢ − p̄)ᵀ,   C n = λ_min n
 */
KB.register("point-cloud", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "method", label: "Down-sampling", options: ["voxel grid", "random", "farthest point"], value: "voxel grid" },
      { k: "size", label: "Voxel size [m] / or keep fraction", min: 0.1, max: 2, step: 0.05, value: 0.5 },
      { k: "kn", label: "Neighbours k for normals", min: 3, max: 40, step: 1, value: 10 },
      { k: "noise", label: "Sensor noise σ [m]", min: 0, max: 0.3, step: 0.01, value: 0.05 },
      { k: "normals", check: true, label: "Show normals", value: true },
    ],
  }, draw);
  function cloud() {
    const r = KB.rng(8), pts = [], s = w.p.noise;
    for (let i = 0; i < 400; i++) { const x = -9 + 18 * r(); pts.push([x + s * r.normal(), 0.8 * Math.sin(x * 0.6) + s * r.normal()]); }        // ground
    for (let i = 0; i < 150; i++) { const a = Math.PI * r(); pts.push([3 + 1.5 * Math.cos(a) + s * r.normal(), 1.5 + 1.5 * Math.sin(a) + s * r.normal()]); } // barrel
    for (let i = 0; i < 120; i++) { const y = 4 * r(); pts.push([-5 + s * r.normal(), 0.8 * Math.sin(-3) + y + s * r.normal()]); }               // wall
    return pts;
  }
  function sample(pts) {
    const r = KB.rng(3);
    if (w.p.method === "voxel grid") {
      const cells = new Map(), h = w.p.size;
      pts.forEach((p) => { const k = Math.floor(p[0] / h) + "," + Math.floor(p[1] / h); const c = cells.get(k) || [0, 0, 0]; c[0] += p[0]; c[1] += p[1]; c[2]++; cells.set(k, c); });
      return [...cells.values()].map((c) => [c[0] / c[2], c[1] / c[2]]);
    }
    const keep = Math.max(5, Math.round(pts.length * Math.min(1, w.p.size / 2)));
    if (w.p.method === "random") return pts.filter(() => r() < keep / pts.length);
    const out = [pts[0]], d = pts.map((p) => Infinity);
    while (out.length < keep) {
      const last = out[out.length - 1]; let bi = 0;
      pts.forEach((p, i) => { d[i] = Math.min(d[i], (p[0] - last[0]) ** 2 + (p[1] - last[1]) ** 2); if (d[i] > d[bi]) bi = i; });
      out.push(pts[bi]);
    }
    return out;
  }
  function normal(p, pts, k) {
    const nb = pts.map((q) => [q, (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2]).sort((a, b) => a[1] - b[1]).slice(0, k).map((a) => a[0]);
    const m = [nb.reduce((s, q) => s + q[0], 0) / nb.length, nb.reduce((s, q) => s + q[1], 0) / nb.length];
    let a = 0, b = 0, d = 0; nb.forEach((q) => { const x = q[0] - m[0], y = q[1] - m[1]; a += x * x; b += x * y; d += y * y; });
    const tr = (a + d) / 2, det = Math.sqrt(((a - d) / 2) ** 2 + b * b), lmin = tr - det;
    let n = Math.abs(b) > 1e-12 ? [b, lmin - a] : a < d ? [1, 0] : [0, 1];
    const L = Math.hypot(n[0], n[1]); n = [n[0] / L, n[1] / L];
    if (n[0] * (0 - p[0]) + n[1] * (8 - p[1]) < 0) n = [-n[0], -n[1]];   // point it towards the sensor at (0, 8)
    return { n, curv: lmin / (tr * 2 + 1e-12) };
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const pts = cloud(), sm = sample(pts);
    const v = KB.axes(g, [-10, 10], [-2, 8.5], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    pts.forEach((p) => KB.dot(ctx, v, p[0], p[1], 1.3, c.faint));
    ctx.fillStyle = c.muted; ctx.fillText("sensor", v.X(0) - 14, v.Y(8) - 6); KB.dot(ctx, v, 0, 8, 4, c.muted);
    sm.forEach((p) => {
      if (w.p.normals) { const { n, curv } = normal(p, pts, w.p.kn); KB.path(ctx, v, [p, [p[0] + 0.7 * n[0], p[1] + 0.7 * n[1]]], curv > 0.08 ? c.red : c.green, 1.4); }
      KB.dot(ctx, v, p[0], p[1], 2.6, c.line);
    });
    w.say(`<span style="color:${c.faint}">●</span> raw cloud ${pts.length} points &nbsp; <span style="color:${c.line}">●</span> kept ${sm.length} points ` +
      `(${((100 * sm.length) / pts.length).toFixed(0)} %)${w.p.normals ? ` &nbsp; <span style="color:${c.green}">|</span> normals, <span style="color:${c.red}">red</span> where the neighbourhood is curved or noisy` : ""}`);
  }
});

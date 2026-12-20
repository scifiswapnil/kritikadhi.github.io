/* Pose graph SLAM (after PythonRobotics SLAM/GraphBasedSLAM). Nodes are robot poses, edges are relative
 * measurements (odometry between neighbours, loop closures between far-apart poses that see the same place).
 * Gauss-Newton finds the poses that minimise  Σ eᵢⱼᵀ Ωᵢⱼ eᵢⱼ,  eᵢⱼ = (pose j seen from pose i) − (measurement).
 */
KB.register("pose-graph", (el) => {
  const { M } = KB;
  const w = KB.ui(el, {
    height: 360,
    controls: [
      { k: "odo", label: "Odometry heading noise σ [deg]", min: 0, max: 8, step: 0.1, value: 2.5 },
      { k: "loops", check: true, label: "Use loop-closure edges", value: true },
      { k: "step", button: "One Gauss-Newton step" },
      { k: "solve", button: "Optimise" },
      { k: "reset", button: "Reset to odometry" },
    ],
    onChange: () => reset(),
    onButton: (b) => { if (b === "step") gn(); else if (b === "solve") for (let i = 0; i < 10; i++) gn(); else reset(); draw(); },
  }, draw);
  let truth, X, X0, edges, it, cost;
  const rel = (a, b) => { const c = Math.cos(a[2]), s = Math.sin(a[2]), dx = b[0] - a[0], dy = b[1] - a[1]; return [c * dx + s * dy, -s * dx + c * dy, KB.wrap(b[2] - a[2])]; };
  const comp = (a, z) => { const c = Math.cos(a[2]), s = Math.sin(a[2]); return [a[0] + c * z[0] - s * z[1], a[1] + s * z[0] + c * z[1], KB.wrap(a[2] + z[2])]; };
  function reset() {
    const r = KB.rng(31);
    truth = [[0, 0, 0]];
    for (let lap = 0; lap < 2; lap++) for (let side = 0; side < 4; side++) for (let k = 0; k < 8; k++) {
      const p = truth[truth.length - 1]; truth.push(comp(p, [1.5, 0, k === 7 ? Math.PI / 2 : 0]));
    }
    edges = []; X = [[0, 0, 0]];
    for (let i = 1; i < truth.length; i++) {
      const z = rel(truth[i - 1], truth[i]); z[0] += 0.05 * r.normal(); z[1] += 0.05 * r.normal(); z[2] += (w.p.odo * Math.PI / 180) * r.normal();
      edges.push({ i: i - 1, j: i, z, info: [1 / 0.05 ** 2, 1 / 0.05 ** 2, 1 / Math.max(1e-4, (w.p.odo * Math.PI / 180) ** 2)], loop: false });
      X.push(comp(X[i - 1], z));
    }
    if (w.p.loops) for (let i = 0; i < truth.length; i++) for (let j = i + 12; j < truth.length; j++) {
      if (Math.hypot(truth[i][0] - truth[j][0], truth[i][1] - truth[j][1]) < 0.8) {
        const z = rel(truth[i], truth[j]); z[0] += 0.02 * r.normal(); z[1] += 0.02 * r.normal(); z[2] += 0.01 * r.normal();
        edges.push({ i, j, z, info: [2500, 2500, 1e4], loop: true });
      }
    }
    X0 = X.map((p) => p.slice()); it = 0; cost = total();
  }
  function errOf(e) { const p = rel(X[e.i], X[e.j]); return [p[0] - e.z[0], p[1] - e.z[1], KB.wrap(p[2] - e.z[2])]; }
  function total() { return edges.reduce((a, e) => { const r = errOf(e); return a + r[0] * r[0] * e.info[0] + r[1] * r[1] * e.info[1] + r[2] * r[2] * e.info[2]; }, 0); }
  function gn() {
    const n = X.length * 3, H = M.zeros(n, n), b = new Array(n).fill(0);
    edges.forEach((e) => {
      const xi = X[e.i], xj = X[e.j], c = Math.cos(xi[2]), s = Math.sin(xi[2]), dx = xj[0] - xi[0], dy = xj[1] - xi[1];
      const r = errOf(e);
      const A = [[-c, -s, -s * dx + c * dy], [s, -c, -c * dx - s * dy], [0, 0, -1]];
      const B = [[c, s, 0], [-s, c, 0], [0, 0, 1]];
      const blocks = [[e.i, A], [e.j, B]];
      blocks.forEach(([a, Ja]) => {
        for (let p = 0; p < 3; p++) { let g = 0; for (let k = 0; k < 3; k++) g += Ja[k][p] * e.info[k] * r[k]; b[3 * a + p] += g; }
        blocks.forEach(([bb, Jb]) => {
          for (let p = 0; p < 3; p++) for (let q = 0; q < 3; q++) { let h = 0; for (let k = 0; k < 3; k++) h += Ja[k][p] * e.info[k] * Jb[k][q]; H[3 * a + p][3 * bb + q] += h; }
        });
      });
    });
    for (let p = 0; p < 3; p++) H[p][p] += 1e9;   // anchor the first pose
    const dxv = M.flat(M.mul(M.inv(H), M.col(b.map((v) => -v))));
    X = X.map((p, i) => [p[0] + dxv[3 * i], p[1] + dxv[3 * i + 1], KB.wrap(p[2] + dxv[3 * i + 2])]);
    it++; cost = total();
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const all = truth.concat(X0, X);
    const xr = [Math.min(...all.map((p) => p[0])) - 2, Math.max(...all.map((p) => p[0])) + 2], yr = [Math.min(...all.map((p) => p[1])) - 2, Math.max(...all.map((p) => p[1])) + 2];
    const v = KB.axes(g, xr, yr, { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    KB.path(ctx, v, truth, c.fg, 1.5, [5, 4]);
    if (it) KB.path(ctx, v, X0, c.amber, 1.2);
    edges.filter((e) => e.loop).forEach((e) => KB.path(ctx, v, [X[e.i], X[e.j]], c.red, 1.4));
    KB.path(ctx, v, X, c.line, 2);
    X.forEach((p) => KB.pose(ctx, v, p[0], p[1], p[2], c.line, 6));
    const nl = edges.filter((e) => e.loop).length;
    w.say(`<b>- -</b> truth (two laps of a square) &nbsp; <span style="color:${c.line}">━</span> current estimate &nbsp; ` +
      `${it ? `<span style="color:${c.amber}">━</span> odometry-only start &nbsp; ` : ""}<span style="color:${c.red}">━</span> loop closures (${nl})<br>` +
      `${X.length} poses, ${edges.length} edges · Gauss-Newton iterations ${it} · total weighted error ${cost.toExponential(2)}`);
  }
  reset();
});

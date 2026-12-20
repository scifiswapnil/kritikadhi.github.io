/* Iterative closest point (after PythonRobotics SLAM/ICPMatching) with an NDT view (Mapping/ndt_map).
 * Repeat: pair each new point with its nearest reference point, then solve for the rotation R and
 * translation t that minimise Σ‖R pᵢ + t − qᵢ‖² in closed form (SVD of the cross-covariance).
 */
KB.register("icp-matching", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "rot", label: "Initial rotation [deg]", min: -60, max: 60, step: 1, value: 25 },
      { k: "tx", label: "Initial shift x [m]", min: -4, max: 4, step: 0.1, value: 1.5 },
      { k: "ty", label: "Initial shift y [m]", min: -4, max: 4, step: 0.1, value: -1 },
      { k: "noise", label: "Point noise σ [m]", min: 0, max: 0.4, step: 0.01, value: 0.05 },
      { k: "ndt", check: true, label: "Show NDT cells of the reference", value: false },
      { k: "step", button: "One ICP step" },
      { k: "run", button: "Run to convergence" },
      { k: "reset", button: "Reset" },
    ],
    onChange: (k) => (k === "ndt" ? draw() : reset()),
    onButton: (b) => { if (b === "step") iterate(); else if (b === "run") { for (let i = 0; i < 30; i++) if (iterate() < 1e-6) break; } else reset(); draw(); },
  }, draw);
  let ref, cur, hist, pairs = [];
  function shape(r) {   // a room corner with a pillar, as a lidar would see it
    const pts = [];
    for (let x = -6; x <= 4; x += 0.35) pts.push([x, -3]);
    for (let y = -3; y <= 4; y += 0.35) pts.push([4, y]);
    for (let x = -6; x <= -1; x += 0.35) pts.push([x, 2.5]);
    for (let a = 0; a < 2 * Math.PI; a += 0.4) pts.push([-1.5 + 0.8 * Math.cos(a), -0.5 + 0.8 * Math.sin(a)]);
    return pts.map((p) => [p[0] + w.p.noise * r.normal(), p[1] + w.p.noise * r.normal()]);
  }
  function reset() {
    ref = shape(KB.rng(1));
    const a = (w.p.rot * Math.PI) / 180, c = Math.cos(a), s = Math.sin(a);
    cur = shape(KB.rng(2)).map((p) => [c * p[0] - s * p[1] + w.p.tx, s * p[0] + c * p[1] + w.p.ty]);
    hist = [err()]; pairs = [];
  }
  function nearest(p) { let b = 0, bd = Infinity; ref.forEach((q, i) => { const d = (q[0] - p[0]) ** 2 + (q[1] - p[1]) ** 2; if (d < bd) { bd = d; b = i; } }); return [b, bd]; }
  function err() { return Math.sqrt(cur.reduce((a, p) => a + nearest(p)[1], 0) / cur.length); }
  function iterate() {
    pairs = cur.map((p) => [p, ref[nearest(p)[0]]]);
    const n = pairs.length, mp = [0, 0], mq = [0, 0];
    pairs.forEach(([p, q]) => { mp[0] += p[0] / n; mp[1] += p[1] / n; mq[0] += q[0] / n; mq[1] += q[1] / n; });
    let sxx = 0, sxy = 0, syx = 0, syy = 0;
    pairs.forEach(([p, q]) => { const a = [p[0] - mp[0], p[1] - mp[1]], b = [q[0] - mq[0], q[1] - mq[1]]; sxx += a[0] * b[0]; sxy += a[0] * b[1]; syx += a[1] * b[0]; syy += a[1] * b[1]; });
    const th = Math.atan2(sxy - syx, sxx + syy);   // the 2D closed form of the SVD solution
    const c = Math.cos(th), s = Math.sin(th), t = [mq[0] - (c * mp[0] - s * mp[1]), mq[1] - (s * mp[0] + c * mp[1])];
    cur = cur.map((p) => [c * p[0] - s * p[1] + t[0], s * p[0] + c * p[1] + t[1]]);
    const e = err(), de = Math.abs(hist[hist.length - 1] - e); hist.push(e); return de;
  }
  function ndtCells() {
    const cells = {};
    ref.forEach((p) => { const k = Math.floor(p[0] / 2) + "," + Math.floor(p[1] / 2); (cells[k] = cells[k] || []).push(p); });
    return Object.values(cells).filter((a) => a.length >= 3).map((a) => {
      const n = a.length, m = [a.reduce((s, p) => s + p[0], 0) / n, a.reduce((s, p) => s + p[1], 0) / n];
      const P = [[0.01, 0], [0, 0.01]];
      a.forEach((p) => { const d = [p[0] - m[0], p[1] - m[1]]; P[0][0] += d[0] * d[0] / n; P[0][1] += d[0] * d[1] / n; P[1][1] += d[1] * d[1] / n; });
      P[1][0] = P[0][1]; return { m, P };
    });
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-9, 9], [-6, 7], { equal: true, xlabel: "x [m]", ylabel: "y [m]", width: g.W * 0.68 });
    if (w.p.ndt) {
      for (let x = -10; x <= 10; x += 2) KB.path(ctx, v, [[x, -6], [x, 7]], c.grid, 1, [2, 3]);
      for (let y = -6; y <= 8; y += 2) KB.path(ctx, v, [[-9, y], [9, y]], c.grid, 1, [2, 3]);
      ndtCells().forEach(({ m, P }) => KB.ellipse(ctx, v, m[0], m[1], P, c.green, 2, 0.15));
    }
    pairs.forEach(([p, q]) => KB.path(ctx, v, [p, q], c.faint, 0.8));
    ref.forEach((p) => KB.dot(ctx, v, p[0], p[1], 2.4, c.fg));
    cur.forEach((p) => KB.dot(ctx, v, p[0], p[1], 2.4, c.line));
    // error plot on the right
    const x0 = g.W * 0.7, pv = KB.view({ x: x0 + 30, y: 20, w: g.W - x0 - 40, h: g.H - 60 }, [0, Math.max(8, hist.length)], [0, Math.max(...hist) * 1.1], false);
    ctx.strokeStyle = c.grid; ctx.strokeRect(pv.box.x, pv.box.y, pv.box.w, pv.box.h);
    KB.path(ctx, pv, hist.map((e, i) => [i, e]), c.acc, 2);
    hist.forEach((e, i) => KB.dot(ctx, pv, i, e, 2.5, c.acc));
    ctx.fillStyle = c.muted; ctx.fillText("RMS distance vs iteration", pv.box.x, 12);
    w.say(`● reference scan &nbsp; <span style="color:${c.line}">●</span> new scan &nbsp; grey lines = nearest-neighbour pairs` +
      `${w.p.ndt ? ` &nbsp; <span style="color:${c.green}">◯</span> NDT: one Gaussian per 2 m cell` : ""}<br>iteration ${hist.length - 1} · RMS distance ${hist[hist.length - 1].toFixed(3)} m`);
  }
  reset();
});

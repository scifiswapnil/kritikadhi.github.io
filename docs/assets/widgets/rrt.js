/* RRT, RRT* and Informed RRT* (after PythonRobotics PathPlanning/RRT, RRTStar, InformedRRTStar).
 * RRT:  sample x_rand, find nearest tree node, steer a step η toward it, add it if the edge is collision free.
 * RRT*: also choose the cheapest parent within radius r_n = γ (log n / n)^(1/d), then rewire neighbours
 *       through the new node if that makes them cheaper.
 * Informed RRT*: once a path of cost c_best exists, only sample inside the ellipse of points that could
 *       possibly improve it: ‖x − start‖ + ‖x − goal‖ ≤ c_best.
 */
KB.register("rrt", (el) => {
  const OBS = [[5, 5, 1.2], [3, 6, 1], [3, 8, 1.1], [3, 10, 1], [7, 5, 1], [9, 5, 1.1], [8, 10, 1], [11, 9, 1.3], [6, 1.5, 1]];
  const START = [0.5, 0.5], GOAL = [13, 11], XR = [-1, 15], YR = [-1, 13];
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "algo", label: "Algorithm", options: ["RRT", "RRT*", "Informed RRT*"], value: "RRT*" },
      { k: "eta", label: "Step size η [m]", min: 0.2, max: 3, step: 0.1, value: 1 },
      { k: "iters", label: "Samples", min: 100, max: 3000, step: 50, value: 1500 },
      { k: "bias", label: "Goal bias (fraction of samples at the goal)", min: 0, max: 0.5, step: 0.01, value: 0.05 },
      { k: "go", button: "Grow tree" },
    ],
    onChange: () => grow(), onButton: () => grow(),
  }, null);
  let T, best, k, anim, seed = 1, costHist, firstAt = 0;
  const dist = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  const freeSeg = (a, b) => {
    for (const [ox, oy, r] of OBS) {
      const dx = b[0] - a[0], dy = b[1] - a[1], L2 = dx * dx + dy * dy || 1e-12;
      const t = Math.max(0, Math.min(1, ((ox - a[0]) * dx + (oy - a[1]) * dy) / L2));
      if (Math.hypot(a[0] + t * dx - ox, a[1] + t * dy - oy) <= r + 0.15) return false;
    }
    return true;
  };
  function grow() {
    if (anim) anim.stop();
    const r = KB.rng(seed++);
    T = [{ p: START.slice(), parent: -1, c: 0, kids: [] }]; best = null; k = 0; costHist = [];
    const algo = w.p.algo, star = algo !== "RRT";
    const sample = () => {
      if (r() < w.p.bias) return GOAL.slice();
      if (algo === "Informed RRT*" && best) {
        const cb = best.c, cmin = dist(START, GOAL), a = cb / 2, bb = Math.sqrt(Math.max(cb * cb - cmin * cmin, 0)) / 2;
        const th = Math.atan2(GOAL[1] - START[1], GOAL[0] - START[0]), cx = (START[0] + GOAL[0]) / 2, cy = (START[1] + GOAL[1]) / 2;
        const rr = Math.sqrt(r()), ang = 2 * Math.PI * r(), x = a * rr * Math.cos(ang), y = bb * rr * Math.sin(ang);
        return [cx + x * Math.cos(th) - y * Math.sin(th), cy + x * Math.sin(th) + y * Math.cos(th)];
      }
      return [XR[0] + r() * (XR[1] - XR[0]), YR[0] + r() * (YR[1] - YR[0])];
    };
    const step = () => {
      const xr = sample();
      let ni = 0, nd = Infinity; T.forEach((n, i) => { const d = dist(n.p, xr); if (d < nd) { nd = d; ni = i; } });
      const np = T[ni].p, s = Math.min(w.p.eta, nd); if (nd < 1e-9) return;
      const xn = [np[0] + ((xr[0] - np[0]) / nd) * s, np[1] + ((xr[1] - np[1]) / nd) * s];
      if (!freeSeg(np, xn)) return;
      let parent = ni, c = T[ni].c + s;
      let near = [];
      if (star) {
        const rad = Math.min(30 * Math.sqrt(Math.log(T.length + 1) / (T.length + 1)), w.p.eta * 3);
        T.forEach((n, i) => { if (dist(n.p, xn) <= rad) near.push(i); });
        near.forEach((i) => { const cc = T[i].c + dist(T[i].p, xn); if (cc < c && freeSeg(T[i].p, xn)) { c = cc; parent = i; } });
      }
      T.push({ p: xn, parent, c, kids: [] }); const nid = T.length - 1; T[parent].kids.push(nid);
      if (star) near.forEach((i) => {   // rewire
        const cc = c + dist(T[i].p, xn);
        if (cc < T[i].c - 1e-9 && freeSeg(xn, T[i].p)) { const dc = T[i].c - cc, op = T[T[i].parent].kids; op.splice(op.indexOf(i), 1); T[i].parent = nid; T[nid].kids.push(i); propagate(i, dc); }
      });
      if (dist(xn, GOAL) <= w.p.eta && freeSeg(xn, GOAL)) {
        const cg = c + dist(xn, GOAL);
        if (!best || cg < best.c) best = { node: nid, c: cg };
      }
      if (best) best.c = T[best.node].c + dist(T[best.node].p, GOAL);
    };
    function propagate(i, dc) { T[i].c -= dc; T[i].kids.forEach((j) => propagate(j, dc)); }
    // RRT stops at the first solution; the star variants keep improving it.
    anim = KB.loop(w, () => {
      for (let m = 0; m < 15 && k < w.p.iters; m++, k++) { step(); if (best) { if (algo === "RRT") { firstAt = k + 1; k = w.p.iters; break; } } }
      if (best) costHist.push(best.c);
      draw(); return k < w.p.iters;
    });
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, XR, YR, { equal: true, nolabels: true });
    OBS.forEach(([x, y, r]) => { ctx.fillStyle = c.faint; ctx.beginPath(); ctx.arc(v.X(x), v.Y(y), r * v.s, 0, 2 * Math.PI); ctx.fill(); });
    if (w.p.algo === "Informed RRT*" && best) {
      const cb = best.c, cmin = dist(START, GOAL), a = cb / 2, b = Math.sqrt(Math.max(cb * cb - cmin * cmin, 0)) / 2;
      ctx.save(); ctx.translate(v.X((START[0] + GOAL[0]) / 2), v.Y((START[1] + GOAL[1]) / 2)); ctx.rotate(-Math.atan2(GOAL[1] - START[1], GOAL[0] - START[0]));
      ctx.setLineDash([4, 4]); ctx.strokeStyle = c.amber; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.ellipse(0, 0, a * v.s, b * v.s, 0, 0, 2 * Math.PI); ctx.stroke(); ctx.restore(); ctx.setLineDash([]);
    }
    ctx.strokeStyle = c.acc; ctx.globalAlpha = 0.45; ctx.lineWidth = 1; ctx.beginPath();
    T.forEach((n) => { if (n.parent >= 0) { const q = T[n.parent].p; ctx.moveTo(v.X(q[0]), v.Y(q[1])); ctx.lineTo(v.X(n.p[0]), v.Y(n.p[1])); } });
    ctx.stroke(); ctx.globalAlpha = 1;
    if (best) { const pts = [GOAL]; let i = best.node; while (i >= 0) { pts.push(T[i].p); i = T[i].parent; } KB.path(ctx, v, pts, c.line, 3); }
    KB.dot(ctx, v, START[0], START[1], 6, c.green); KB.dot(ctx, v, GOAL[0], GOAL[1], 6, c.red);
    w.say(`${w.p.algo}: ${w.p.algo === "RRT" && best ? `stopped at the first path after ${firstAt}` : k} samples · ${T.length} nodes · ` + (best ? `path cost ${best.c.toFixed(2)} m (straight line ${dist(START, GOAL).toFixed(2)} m)` : "no path yet") +
      (w.p.algo === "Informed RRT*" && best ? ` · <span style="color:${c.amber}">- -</span> informed sampling ellipse` : ""));
  }
  grow();
});

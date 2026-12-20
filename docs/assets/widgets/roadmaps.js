/* Roadmap planners (after PythonRobotics PathPlanning/ProbabilisticRoadMap, VoronoiRoadMap, VisibilityRoadMap).
 * Build a graph of free points once, connect points that can see each other, then search it with Dijkstra.
 *   PRM: random free samples, each joined to its k nearest neighbours.
 *   Voronoi: points equally far from the two nearest obstacles (maximum clearance), joined the same way.
 *   Visibility: obstacle corners, joined whenever the straight segment between them is free (shortest paths).
 */
KB.register("roadmaps", (el) => {
  const RECTS = [[2, 1, 4, 6], [6, 7, 9, 10], [7, 0, 8.5, 4.5], [11, 3, 13, 8], [3, 8, 5, 11]];
  const START = [0.5, 0.5], GOAL = [14, 11], XR = [0, 15], YR = [0, 12];
  const w = KB.ui(el, {
    height: 330,
    controls: [
      { k: "algo", label: "Roadmap", options: ["PRM", "Voronoi", "Visibility graph"], value: "PRM" },
      { k: "n", label: "PRM samples", min: 20, max: 600, step: 10, value: 150 },
      { k: "k", label: "Neighbours k", min: 2, max: 20, step: 1, value: 8 },
      { k: "margin", label: "Robot radius [m]", min: 0, max: 0.8, step: 0.05, value: 0.3 },
      { k: "seed", button: "New samples" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 1;
  const inRect = (p, R, m) => p[0] > R[0] - m && p[0] < R[2] + m && p[1] > R[1] - m && p[1] < R[3] + m;
  const freePt = (p, m) => p[0] >= XR[0] && p[0] <= XR[1] && p[1] >= YR[0] && p[1] <= YR[1] && !RECTS.some((R) => inRect(p, R, m));
  const freeSeg = (a, b, m) => { const n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 0.05); for (let i = 0; i <= n; i++) { const t = i / n; if (!freePt([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], m)) return false; } return true; };
  const rectDist = (p, R) => Math.hypot(Math.max(R[0] - p[0], 0, p[0] - R[2]), Math.max(R[1] - p[1], 0, p[1] - R[3]));
  function nodes(m) {
    const r = KB.rng(seed);
    if (w.p.algo === "PRM") { const out = []; let guard = 0; while (out.length < w.p.n && guard++ < 20000) { const p = [XR[0] + r() * (XR[1] - XR[0]), YR[0] + r() * (YR[1] - YR[0])]; if (freePt(p, m)) out.push(p); } return out; }
    if (w.p.algo === "Voronoi") {
      const out = [];
      for (let x = 0.1; x < XR[1]; x += 0.25) for (let y = 0.1; y < YR[1]; y += 0.25) {
        const p = [x, y]; if (!freePt(p, m)) continue;
        const d = RECTS.map((R) => rectDist(p, R)).concat([p[0] - XR[0], XR[1] - p[0], p[1] - YR[0], YR[1] - p[1]]).sort((a, b) => a - b);
        if (d[1] - d[0] < 0.3) out.push(p);
      }
      return out;
    }
    const e = m + 0.02, out = [];
    RECTS.forEach((R) => [[R[0] - e, R[1] - e], [R[2] + e, R[1] - e], [R[2] + e, R[3] + e], [R[0] - e, R[3] + e]].forEach((p) => freePt(p, m) && out.push(p)));
    return out;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g, m = w.p.margin;
    const v = KB.axes(g, XR, YR, { equal: true, nolabels: true });
    RECTS.forEach((R) => { ctx.fillStyle = c.faint; ctx.fillRect(v.X(R[0]), v.Y(R[3]), (R[2] - R[0]) * v.s, (R[3] - R[1]) * v.s);
      if (m) { ctx.strokeStyle = c.faint; ctx.setLineDash([3, 3]); ctx.strokeRect(v.X(R[0] - m), v.Y(R[3] + m), (R[2] - R[0] + 2 * m) * v.s, (R[3] - R[1] + 2 * m) * v.s); ctx.setLineDash([]); } });
    const P = [START, GOAL, ...nodes(m)], n = P.length, adj = P.map(() => []), done = new Set();
    const vis = w.p.algo === "Visibility graph";
    for (let i = 0; i < n; i++) {
      const cand = P.map((q, j) => [j, Math.hypot(q[0] - P[i][0], q[1] - P[i][1])]).filter(([j]) => j !== i).sort((a, b) => a[1] - b[1]);
      (vis ? cand : cand.slice(0, w.p.k)).forEach(([j, d]) => { const key = Math.min(i, j) * n + Math.max(i, j); if (done.has(key)) return; done.add(key);
        if (freeSeg(P[i], P[j], m * 0.98)) { adj[i].push([j, d]); adj[j].push([i, d]); } });
    }
    ctx.strokeStyle = c.acc; ctx.globalAlpha = 0.3; ctx.lineWidth = 1; ctx.beginPath();
    adj.forEach((a, i) => a.forEach(([j]) => { if (j > i) { ctx.moveTo(v.X(P[i][0]), v.Y(P[i][1])); ctx.lineTo(v.X(P[j][0]), v.Y(P[j][1])); } }));
    ctx.stroke(); ctx.globalAlpha = 1;
    P.forEach((p) => KB.dot(ctx, v, p[0], p[1], 2, c.acc));
    // Dijkstra from START (0) to GOAL (1)
    const dist = new Array(n).fill(Infinity), par = new Array(n).fill(-1), H = new KB.Heap(); dist[0] = 0; H.push(0, 0);
    while (H.size) { const u = H.pop(); if (u === 1) break; adj[u].forEach(([j, d]) => { if (dist[u] + d < dist[j]) { dist[j] = dist[u] + d; par[j] = u; H.push(j, dist[j]); } }); }
    let edges = 0; adj.forEach((a) => (edges += a.length));
    if (isFinite(dist[1])) {
      const path = []; let u = 1; while (u >= 0) { path.push(P[u]); u = par[u]; }
      KB.path(ctx, v, path, c.line, 3);
      let clear = Infinity; for (let i = 1; i < path.length; i++) for (let t = 0; t <= 1; t += 0.05) { const p = [path[i - 1][0] + (path[i][0] - path[i - 1][0]) * t, path[i - 1][1] + (path[i][1] - path[i - 1][1]) * t]; clear = Math.min(clear, ...RECTS.map((R) => rectDist(p, R))); }
      w.say(`${w.p.algo}: ${n} nodes, ${edges / 2} edges · path length ${dist[1].toFixed(2)} m · closest approach to an obstacle ${clear.toFixed(2)} m`);
    } else w.say(`${w.p.algo}: ${n} nodes, ${edges / 2} edges · start and goal are not connected (add samples or neighbours)`);
    KB.dot(ctx, v, START[0], START[1], 6, c.green); KB.dot(ctx, v, GOAL[0], GOAL[1], 6, c.red);
  }
});

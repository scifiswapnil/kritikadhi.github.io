/* Hybrid A* (after PythonRobotics PathPlanning/HybridAStar). A* over (x, y, θ) cells, but each node keeps its
 * exact continuous pose, and children come from driving short arcs the car can really follow (bicycle model):
 *   x' = v cos θ,  y' = v sin θ,  θ' = v tan(δ) / L,   δ ∈ {−δmax, −δmax/2, 0, δmax/2, δmax},  v = ±1
 * Cost = arc length (reverse costs more, switching direction costs extra). Heuristic = obstacle-aware 2D
 * distance (Dijkstra from the goal on a grid), which keeps the search pointed the right way.
 */
KB.register("hybrid-astar", (el) => {
  const XR = [0, 32], YR = [0, 20], WB = 2.5, ARC = 1.2, RES = 1, NYAW = 24;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "scene", label: "Scenario", options: ["parallel parking", "U-turn in a corridor", "open lot"], value: "parallel parking" },
      { k: "steer", label: "Max steering δmax [deg]", min: 15, max: 40, step: 1, value: 33 },
      { k: "rev", label: "Reverse cost multiplier", min: 1, max: 10, step: 0.5, value: 2 },
      { k: "go", button: "Plan" },
    ],
    onChange: () => plan(), onButton: () => plan(),
  }, null);
  let res = null;
  function scene() {
    if (w.p.scene === "parallel parking") return { rects: [[0, 0, 32, 0.8], [3, 0.8, 12, 3], [21, 0.8, 30, 3], [0, 11, 32, 20]], start: [3, 7, 0], goal: [14.5, 2, 0] };
    if (w.p.scene === "U-turn in a corridor") return { rects: [[0, 0, 32, 1], [0, 10.5, 32, 20], [0, 1, 1, 10.5]], start: [4, 3.5, 0], goal: [8, 8, Math.PI] };
    return { rects: [[10, 0, 12, 12], [20, 8, 22, 20]], start: [3, 3, Math.PI / 2], goal: [28, 16, 0] };
  }
  function plan() {
    const sc = scene(), t0 = performance.now();
    const collides = (x, y, th) => {
      for (const s of [-0.6, 1.2, 3.0]) {   // three circles cover a 4.5 m × 2 m car (rear axle at x, y)
        const cx = x + s * Math.cos(th), cy = y + s * Math.sin(th), r = 1.15;
        if (cx < XR[0] + r || cx > XR[1] - r || cy < YR[0] + 0.1 || cy > YR[1] - 0.1) return true;
        for (const R of sc.rects) { const dx = Math.max(R[0] - cx, 0, cx - R[2]), dy = Math.max(R[1] - cy, 0, cy - R[3]); if (dx * dx + dy * dy < r * r) return true; }
      }
      return false;
    };
    // holonomic-with-obstacles heuristic
    const NX = XR[1] / RES, NY = YR[1] / RES, hgrid = new Float64Array(NX * NY).fill(Infinity), H0 = new KB.Heap();
    const occ = (i, j) => sc.rects.some((R) => i + 0.5 > R[0] - 0.8 && i + 0.5 < R[2] + 0.8 && j + 0.5 > R[1] - 0.8 && j + 0.5 < R[3] + 0.8);
    const gi = Math.floor(sc.goal[1]) * NX + Math.floor(sc.goal[0]); hgrid[gi] = 0; H0.push(gi, 0);
    while (H0.size) { const c = H0.pop(), i = c % NX, j = (c / NX) | 0;
      for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]]) { const a = i + di, b = j + dj; if (a < 0 || b < 0 || a >= NX || b >= NY) continue;
        const n = b * NX + a, nd = hgrid[c] + Math.hypot(di, dj); if (nd < hgrid[n] && (!occ(a, b) || n === gi)) { hgrid[n] = nd; H0.push(n, nd); } } }
    const heur = (x, y) => { const i = Math.min(NX - 1, Math.max(0, Math.floor(x))), j = Math.min(NY - 1, Math.max(0, Math.floor(y))); const v = hgrid[j * NX + i]; return isFinite(v) ? Math.max(v, Math.hypot(x - sc.goal[0], y - sc.goal[1])) : 1e3; };
    const dmax = (w.p.steer * Math.PI) / 180, steers = [-dmax, -dmax / 2, 0, dmax / 2, dmax];
    const key = (x, y, th) => (Math.floor(y / RES) * NX + Math.floor(x / RES)) * NYAW + (((Math.round(th / (2 * Math.PI / NYAW)) % NYAW) + NYAW) % NYAW);
    const nodes = [{ x: sc.start[0], y: sc.start[1], th: sc.start[2], g: 0, dir: 1, par: -1, arc: null }];
    const best = new Map(), closed = new Set(), H = new KB.Heap(); H.push(0, heur(sc.start[0], sc.start[1]));
    let goalNode = -1, expanded = 0; const explored = [];
    while (H.size && expanded < 15000) {
      const ni = H.pop(), n = nodes[ni], k = key(n.x, n.y, n.th);
      if (closed.has(k)) continue; closed.add(k); expanded++;
      if (Math.hypot(n.x - sc.goal[0], n.y - sc.goal[1]) < 1.0 && Math.abs(KB.wrap(n.th - sc.goal[2])) < 0.35) { goalNode = ni; break; }
      for (const dir of [1, -1]) for (const d of steers) {
        let x = n.x, y = n.y, th = n.th, ok = true; const arc = [[x, y]], st = 8, ds = (dir * ARC) / st;
        for (let s = 0; s < st; s++) { x += ds * Math.cos(th); y += ds * Math.sin(th); th = KB.wrap(th + (ds * Math.tan(d)) / WB); if (collides(x, y, th)) { ok = false; break; } arc.push([x, y]); }
        if (!ok) continue;
        const kk = key(x, y, th); if (closed.has(kk)) continue;
        const g = n.g + ARC * (dir < 0 ? w.p.rev : 1) + (dir !== n.dir ? 4 : 0) + Math.abs(d) * 0.6;
        if (best.has(kk) && best.get(kk) <= g) continue; best.set(kk, g);
        nodes.push({ x, y, th, g, dir, par: ni, arc }); H.push(nodes.length - 1, g + heur(x, y) * 1.1); explored.push(arc);
      }
    }
    const path = []; let rev = 0; for (let i = goalNode; i > 0; i = nodes[i].par) { path.unshift(nodes[i]); if (nodes[i].dir < 0) rev++; }
    res = { sc, explored, path, expanded, found: goalNode >= 0, ms: performance.now() - t0, rev };
    draw();
  }
  function car(ctx, v, x, y, th, col, fill) {
    const pts = [[-1, -1], [3.5, -1], [3.5, 1], [-1, 1]].map(([a, b]) => [x + a * Math.cos(th) - b * Math.sin(th), y + a * Math.sin(th) + b * Math.cos(th)]);
    ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(v.X(p[0]), v.Y(p[1])) : ctx.moveTo(v.X(p[0]), v.Y(p[1])))); ctx.closePath();
    if (fill) { ctx.fillStyle = col; ctx.globalAlpha = 0.25; ctx.fill(); ctx.globalAlpha = 1; } ctx.strokeStyle = col; ctx.lineWidth = 1.2; ctx.stroke();
  }
  function draw() {
    if (!res) return;
    const g = w.frame(), { ctx, c } = g, { sc } = res;
    const v = KB.axes(g, XR, YR, { equal: true, nolabels: true });
    sc.rects.forEach((R) => { ctx.fillStyle = c.faint; ctx.fillRect(v.X(R[0]), v.Y(R[3]), (R[2] - R[0]) * v.s, (R[3] - R[1]) * v.s); });
    ctx.strokeStyle = "rgba(124,58,237,.25)"; ctx.lineWidth = 1; ctx.beginPath();
    res.explored.forEach((a) => a.forEach((p, i) => (i ? ctx.lineTo(v.X(p[0]), v.Y(p[1])) : ctx.moveTo(v.X(p[0]), v.Y(p[1]))))); ctx.stroke();
    res.path.forEach((n, i) => { KB.path(ctx, v, n.arc, n.dir > 0 ? c.line : c.amber, 3); if (i % 2 === 0) car(ctx, v, n.x, n.y, n.th, n.dir > 0 ? c.line : c.amber, false); });
    car(ctx, v, sc.start[0], sc.start[1], sc.start[2], c.green, true); car(ctx, v, sc.goal[0], sc.goal[1], sc.goal[2], c.red, true);
    const len = res.path.length * ARC;
    w.say(`<span style="color:${c.line}">━</span> forward &nbsp; <span style="color:${c.amber}">━</span> reverse &nbsp; <span style="color:#7c3aed">━</span> explored arcs · ` +
      (res.found ? `path ${len.toFixed(1)} m with ${res.rev} reverse arcs` : "no path found within the node budget") + ` · ${res.expanded} nodes expanded in ${res.ms.toFixed(0)} ms`);
  }
  plan();
});

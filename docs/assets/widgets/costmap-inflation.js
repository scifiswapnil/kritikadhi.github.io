/* A Nav2-style costmap: lethal obstacle cells, an inscribed radius (the robot's footprint would touch),
 * and an exponential inflation that makes planners keep a margin.
 *   cost(d) = 254 if d = 0 (lethal),  253 if d ≤ r_inscribed,  252 · exp(−k (d − r_inscribed)) for d ≤ r_inflation, else 0
 * A grid A* path (cost added to distance) shows how inflation pushes the path away from walls.
 * Tap cells to add or remove obstacles.
 */
KB.register("costmap-inflation", (el) => {
  const GW = 40, GH = 24, res = 0.1; // 4 m × 2.4 m at 10 cm cells
  const occ = new Uint8Array(GW * GH);
  const box = (x0, y0, x1, y1) => { for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) occ[y * GW + x] = 1; };
  box(12, 0, 13, 13); box(25, 10, 26, 23); box(0, 0, 39, 0); box(0, 23, 39, 23); box(0, 0, 0, 23); box(39, 0, 39, 23); box(18, 17, 21, 18);
  const w = KB.ui(el, {
    height: 300,
    caption: "Black: obstacles from the map or sensors. Red band: the robot's centre cannot go here without its body touching. Purple fade: inflation cost. Yellow: the cheapest path. Tap to edit obstacles.",
    controls: [
      { k: "rin", label: "inscribed radius (robot half-width) [m]", min: 0.05, max: 0.4, step: 0.01, value: 0.15 },
      { k: "rinf", label: "inflation radius [m]", min: 0.1, max: 1.2, step: 0.05, value: 0.6 },
      { k: "k", label: "cost scaling factor", min: 0.5, max: 15, step: 0.5, value: 3 },
      { k: "wcost", label: "planner cost weight", min: 0, max: 3, step: 0.1, value: 1 },
    ],
  }, draw);
  let view = null;
  function costs() {
    // brute-force distance transform (small grid)
    const obs = []; for (let i = 0; i < GW * GH; i++) if (occ[i]) obs.push([i % GW, (i / GW) | 0]);
    const C = new Float32Array(GW * GH), R = Math.ceil(w.p.rinf / res) + 1;
    for (let y = 0; y < GH; y++) for (let x = 0; x < GW; x++) {
      let d = 1e9; for (const [ox, oy] of obs) { if (Math.abs(ox - x) > R || Math.abs(oy - y) > R) continue; const dd = Math.hypot(ox - x, oy - y); if (dd < d) d = dd; }
      d *= res; let c = 0;
      if (d === 0) c = 254; else if (d <= w.p.rin) c = 253; else if (d <= w.p.rinf) c = 252 * Math.exp(-w.p.k * (d - w.p.rin));
      C[y * GW + x] = c;
    }
    return C;
  }
  function plan(C, s, gl) {
    const idx = (x, y) => y * GW + x, dist = new Float32Array(GW * GH).fill(Infinity), prev = new Int32Array(GW * GH).fill(-1), h = new KB.Heap();
    dist[idx(...s)] = 0; h.push(idx(...s), 0);
    while (h.size) {
      const u = h.pop(), ux = u % GW, uy = (u / GW) | 0; if (u === idx(...gl)) break;
      for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]]) {
        const x = ux + dx, y = uy + dy; if (x < 0 || y < 0 || x >= GW || y >= GH) continue; const v = idx(x, y); if (C[v] >= 253) continue;
        const nd = dist[u] + Math.hypot(dx, dy) * (1 + (w.p.wcost * C[v]) / 50);
        if (nd < dist[v]) { dist[v] = nd; prev[v] = u; h.push(v, nd + Math.hypot(gl[0] - x, gl[1] - y)); }
      }
    }
    const path = []; let u = idx(...gl); if (prev[u] < 0) return path; while (u >= 0) { path.push([u % GW, (u / GW) | 0]); u = prev[u]; } return path.reverse();
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const v = (view = KB.view({ x: 6, y: 6, w: W - 12, h: H - 12 }, [0, GW], [0, GH], true)), cs = v.s;
    const C = costs();
    for (let y = 0; y < GH; y++) for (let x = 0; x < GW; x++) {
      const cv = C[y * GW + x], px = v.X(x), py = v.Y(y + 1);
      if (cv === 254) ctx.fillStyle = c.fg; else if (cv === 253) ctx.fillStyle = "rgba(239,68,68,.75)"; else if (cv > 0) ctx.fillStyle = `rgba(124,58,237,${(0.08 + 0.6 * cv / 252).toFixed(3)})`; else ctx.fillStyle = "rgba(0,0,0,0)";
      ctx.fillRect(px, py, cs + 0.5, cs + 0.5);
    }
    ctx.strokeStyle = c.grid; ctx.lineWidth = 0.5;
    for (let x = 0; x <= GW; x++) { ctx.beginPath(); ctx.moveTo(v.X(x), v.Y(0)); ctx.lineTo(v.X(x), v.Y(GH)); ctx.stroke(); }
    for (let y = 0; y <= GH; y++) { ctx.beginPath(); ctx.moveTo(v.X(0), v.Y(y)); ctx.lineTo(v.X(GW), v.Y(y)); ctx.stroke(); }
    const s = [4, 18], gl = [35, 5], p = plan(C, s, gl);
    KB.path(ctx, v, p.map(([x, y]) => [x + 0.5, y + 0.5]), "#fbbf24", 3);
    KB.dot(ctx, v, s[0] + 0.5, s[1] + 0.5, 6, c.green); KB.dot(ctx, v, gl[0] + 0.5, gl[1] + 0.5, 6, c.red);
    let minClear = Infinity; p.forEach(([x, y]) => { /* clearance from obstacles */ for (let i = 0; i < GW * GH; i++) if (occ[i]) { const d = Math.hypot((i % GW) - x, ((i / GW) | 0) - y) * res; if (d < minClear) minClear = d; } });
    w.say(p.length ? `path length ${(p.reduce((s2, q, i) => s2 + (i ? Math.hypot(q[0] - p[i - 1][0], q[1] - p[i - 1][1]) : 0), 0) * res).toFixed(2)} m · closest approach to an obstacle <b>${minClear.toFixed(2)} m</b> (robot half-width ${w.p.rin.toFixed(2)} m) · ` +
      `raise the cost scaling factor and the cost falls off faster, so the path hugs walls; lower it and the path keeps to the middle of corridors.` : `<b>No path</b>: the inscribed (red) zones close every gap. A wider robot or a narrower door means the planner correctly refuses.`);
  }
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind !== "down") return; const gx = Math.floor(x), gy = Math.floor(y);
    if (gx <= 0 || gy <= 0 || gx >= GW - 1 || gy >= GH - 1) return; occ[gy * GW + gx] ^= 1; draw();
  });
  w.canvas.classList.add("kb-draggable");
});

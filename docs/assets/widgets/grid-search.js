/* Grid search playground (after PythonRobotics PathPlanning/BreadthFirstSearch, DepthFirstSearch, Dijkstra,
 * GreedyBestFirstSearch, AStar, BidirectionalAStar, BidirectionalBreadthFirstSearch, ThetaStar and FlowField).
 * Every best-first search pops the open node with the smallest  f(n) = g(n) + w·h(n):
 *   Dijkstra w = 0,  A* w = 1,  greedy best-first: f = h only. BFS/DFS ignore costs (queue / stack).
 * Click or drag on the grid to draw or erase walls.
 */
KB.register("grid-search", (el) => {
  const NX = 40, NY = 24;
  const w = KB.ui(el, {
    height: 340,
    caption: "Click and drag on the grid to draw or erase walls. Green = start, violet = goal.",
    controls: [
      { k: "algo", label: "Algorithm", options: ["A*", "Dijkstra", "Greedy best-first", "Breadth-first", "Depth-first", "Bidirectional A*", "Bidirectional BFS", "Theta* (any-angle)", "Flow field"], value: "A*" },
      { k: "hw", label: "Heuristic weight w (A*)", min: 0, max: 5, step: 0.1, value: 1 },
      { k: "diag", check: true, label: "Allow diagonal moves", value: true },
      { k: "run", button: "Animate search" },
      { k: "clear", button: "Clear walls" },
    ],
    onChange: () => { solve(); draw(); },
    onButton: (b) => { if (b === "clear") { walls.fill(0); solve(); draw(); } else animate(); },
  }, draw);
  const walls = new Uint8Array(NX * NY), S = [4, 12], G = [35, 12];
  for (let j = 4; j < 20; j++) walls[j * NX + 20] = 1;
  for (let i = 12; i < 21; i++) walls[4 * NX + i] = 1;
  for (let i = 20; i < 29; i++) walls[19 * NX + i] = 1;
  let res, shown = Infinity, anim = null;
  const id = (i, j) => j * NX + i, free = (i, j) => i >= 0 && j >= 0 && i < NX && j < NY && !walls[id(i, j)];
  function nbrs(i, j) {
    const out = [], d = w.p.diag;
    for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]]) {
      if (!d && di && dj) continue;
      if (!free(i + di, j + dj)) continue;
      if (di && dj && (!free(i + di, j) || !free(i, j + dj))) continue;   // no corner cutting
      out.push([i + di, j + dj, Math.hypot(di, dj)]);
    }
    return out;
  }
  const h = (i, j, g = G) => (w.p.diag ? Math.hypot(i - g[0], j - g[1]) : Math.abs(i - g[0]) + Math.abs(j - g[1]));
  function los(a, b) {   // grid line of sight (sampled)
    const n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) * 3);
    for (let k = 0; k <= n; k++) { const t = k / n, x = a[0] + (b[0] - a[0]) * t, y = a[1] + (b[1] - a[1]) * t;
      if (!free(Math.round(x), Math.round(y))) return false; }
    return true;
  }
  function solve() {
    const algo = w.p.algo, order = [], parent = new Int32Array(NX * NY).fill(-1), g = new Float64Array(NX * NY).fill(Infinity);
    const closed = new Uint8Array(NX * NY), si = id(...S), gi = id(...G);
    g[si] = 0; parent[si] = si;
    if (algo === "Flow field") {
      // Dijkstra from the goal over the whole grid, every cell then points downhill
      const H = new KB.Heap(); g.fill(Infinity); g[gi] = 0; H.push(gi, 0);
      while (H.size) { const c = H.pop(); if (closed[c]) continue; closed[c] = 1; order.push(c);
        const ci = c % NX, cj = (c / NX) | 0;
        nbrs(ci, cj).forEach(([a, b, cost]) => { const n = id(a, b); if (g[c] + cost < g[n]) { g[n] = g[c] + cost; H.push(n, g[n]); } }); }
      const path = []; let c = si, guard = 0;
      while (c !== gi && isFinite(g[c]) && guard++ < 5000) { path.push(c); const ci = c % NX, cj = (c / NX) | 0;
        let best = c; nbrs(ci, cj).forEach(([a, b]) => { const n = id(a, b); if (g[n] < g[best]) best = n; }); if (best === c) break; c = best; }
      if (c === gi) path.push(gi);
      res = { order, path: c === gi ? path : [], field: g, cost: g[si] }; return;
    }
    if (algo === "Bidirectional A*") {
      const gb = new Float64Array(NX * NY).fill(Infinity), pb = new Int32Array(NX * NY).fill(-1), cb = new Uint8Array(NX * NY);
      gb[gi] = 0; pb[gi] = gi;
      const Hf = new KB.Heap(), Hb = new KB.Heap(); Hf.push(si, h(...S)); Hb.push(gi, h(...G, S));
      let meet = -1, best = Infinity;
      while (Hf.size && Hb.size) {
        for (const [H, gg, pp, cc, other, tgt] of [[Hf, g, parent, closed, gb, G], [Hb, gb, pb, cb, g, S]]) {
          const c = H.pop(); if (c === undefined || cc[c]) continue; cc[c] = 1; order.push(c);
          if (gg[c] + other[c] < best) { best = gg[c] + other[c]; meet = c; }
          const ci = c % NX, cj = (c / NX) | 0;
          nbrs(ci, cj).forEach(([a, b, cost]) => { const n = id(a, b); if (gg[c] + cost < gg[n]) { gg[n] = gg[c] + cost; pp[n] = c; H.push(n, gg[n] + h(a, b, tgt)); }
            if (gg[c] + cost + other[n] < best) { best = gg[c] + cost + other[n]; meet = n; } });
        }
        if (meet >= 0 && closed[meet] && cb[meet]) break;   // the two frontiers have met
      }
      const path = []; if (meet >= 0) { let c = meet; while (c !== si) { path.unshift(c); c = parent[c]; } path.unshift(si); c = meet; while (c !== gi) { c = pb[c]; path.push(c); } }
      res = { order, path, cost: best }; return;
    }
    if (algo === "Bidirectional BFS") {
      // two breadth-first waves, one from each end, take turns; stop when one wave reaches a cell the other has seen
      const pb = new Int32Array(NX * NY).fill(-1); pb[gi] = gi;
      const qf = [si], qb = [gi]; let meet = -1;
      while (qf.length && qb.length && meet < 0) {
        for (const [q, pp, other] of [[qf, parent, pb], [qb, pb, parent]]) {
          if (meet >= 0 || !q.length) continue;
          const c = q.shift(); order.push(c); const ci = c % NX, cj = (c / NX) | 0;
          for (const [a, b] of nbrs(ci, cj)) { const n = id(a, b); if (pp[n] >= 0) continue; pp[n] = c; q.push(n); if (other[n] >= 0) { meet = n; break; } }
        }
      }
      const path = []; if (meet >= 0) { let c = meet; while (c !== si) { path.unshift(c); c = parent[c]; } path.unshift(si); c = meet; while (c !== gi) { c = pb[c]; path.push(c); } }
      let cost = 0; for (let k = 1; k < path.length; k++) cost += Math.hypot(path[k] % NX - path[k - 1] % NX, ((path[k] / NX) | 0) - ((path[k - 1] / NX) | 0));
      res = { order, path, cost }; return;
    }
    // BFS / DFS / Dijkstra / Greedy / A* / Theta*
    const fifo = [], H = new KB.Heap();
    const push = (c, gc, i, j) => {
      if (algo === "Breadth-first" || algo === "Depth-first") fifo.push(c);
      else H.push(c, algo === "Dijkstra" ? gc : algo === "Greedy best-first" ? h(i, j) : gc + (algo === "A*" ? w.p.hw : 1) * h(i, j));
    };
    push(si, 0, ...S);
    let found = false;
    while (algo === "Breadth-first" || algo === "Depth-first" ? fifo.length : H.size) {
      const c = algo === "Breadth-first" ? fifo.shift() : algo === "Depth-first" ? fifo.pop() : H.pop();
      if (closed[c]) continue; closed[c] = 1; order.push(c);
      if (c === gi) { found = true; break; }
      const ci = c % NX, cj = (c / NX) | 0;
      for (const [a, b, cost] of nbrs(ci, cj)) {
        const n = id(a, b);
        if (algo === "Breadth-first" || algo === "Depth-first") { if (parent[n] < 0) { parent[n] = c; g[n] = g[c] + cost; push(n); } continue; }
        if (closed[n]) continue;
        let par = c;
        if (algo === "Theta* (any-angle)") { const pc = parent[c]; if (pc >= 0 && los([pc % NX, (pc / NX) | 0], [a, b])) par = pc; }
        const gc = g[par] + Math.hypot(a - (par % NX), b - ((par / NX) | 0));
        if (gc < g[n]) { g[n] = gc; parent[n] = par; push(n, gc, a, b); }
      }
    }
    const path = []; if (found) { let c = gi; while (c !== si) { path.unshift(c); c = parent[c]; } path.unshift(si); }
    res = { order, path, cost: found ? g[gi] : Infinity };
  }
  function animate() {
    if (anim) anim.stop();
    shown = 0; const per = Math.max(2, Math.round(res.order.length / 180));
    anim = KB.loop(w, () => { shown += per; draw(); if (shown >= res.order.length) { shown = Infinity; draw(); return false; } });
  }
  let view;
  function draw() {
    if (!res) solve();
    const g = w.frame(), { ctx, c } = g;
    view = KB.view({ x: 4, y: 4, w: g.W - 8, h: g.H - 8 }, [0, NX], [0, NY], true);
    const cs = view.s, X = (i) => view.X(i), Y = (j) => view.Y(j + 1);
    const n = Math.min(shown, res.order.length), seen = new Uint8Array(NX * NY);
    for (let k = 0; k < n; k++) seen[res.order[k]] = 1;
    const fmax = res.field ? Math.max(...[...res.field].filter(isFinite)) : 1;
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) {
      const k = id(i, j);
      if (walls[k]) ctx.fillStyle = c.fg;
      else if (res.field && seen[k]) ctx.fillStyle = `hsla(${190 + 90 * (res.field[k] / fmax)}, 70%, 55%, .35)`;
      else if (seen[k]) ctx.fillStyle = "rgba(124,58,237,.18)";
      else ctx.fillStyle = c.grid;
      ctx.fillRect(X(i) + 0.5, Y(j) + 0.5, cs - 1, cs - 1);
    }
    if (res.field && shown === Infinity) {   // flow arrows
      ctx.strokeStyle = c.faint; ctx.lineWidth = 1;
      for (let j = 0; j < NY; j += 2) for (let i = 0; i < NX; i += 2) { if (!free(i, j)) continue; let best = id(i, j);
        nbrs(i, j).forEach(([a, b]) => { if (res.field[id(a, b)] < res.field[best]) best = id(a, b); });
        const bi = best % NX, bj = (best / NX) | 0; if (best === id(i, j)) continue;
        ctx.beginPath(); ctx.moveTo(X(i) + cs / 2, Y(j) + cs / 2); ctx.lineTo(X(i) + cs / 2 + (bi - i) * cs * 0.8, Y(j) + cs / 2 - (bj - j) * cs * 0.8); ctx.stroke(); }
    }
    if (shown === Infinity && res.path.length) {
      ctx.strokeStyle = c.line; ctx.lineWidth = 3; ctx.beginPath();
      res.path.forEach((k, m) => { const px = X(k % NX) + cs / 2, py = Y((k / NX) | 0) + cs / 2; m ? ctx.lineTo(px, py) : ctx.moveTo(px, py); }); ctx.stroke();
    }
    ctx.fillStyle = c.green; ctx.fillRect(X(S[0]), Y(S[1]), cs, cs);
    ctx.fillStyle = c.acc; ctx.fillRect(X(G[0]), Y(G[1]), cs, cs);
    w.say(`${w.p.algo}: expanded ${Math.min(n, res.order.length)} of ${res.order.length} cells · ` +
      (res.path.length ? `path cost ${res.cost.toFixed(2)} (${res.path.length} ${w.p.algo.startsWith("Theta") ? "waypoints" : "cells"})` : "no path found"));
  }
  let painting = null;
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    const i = Math.floor(x), j = Math.floor(y);
    if (kind === "up") { painting = null; return; }
    if (kind === "move" || i < 0 || j < 0 || i >= NX || j >= NY) return;
    if ((i === S[0] && j === S[1]) || (i === G[0] && j === G[1])) return;
    if (kind === "down") painting = walls[id(i, j)] ? 0 : 1;
    if (painting === null) return;
    walls[id(i, j)] = painting; shown = Infinity; solve(); draw();
  });
});

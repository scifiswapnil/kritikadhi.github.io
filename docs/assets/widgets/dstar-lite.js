/* D* Lite (after PythonRobotics PathPlanning/DStarLite and DStar). The robot only sees walls within its
 * sensor radius; unknown cells are assumed free. When it discovers a wall it repairs its plan instead of
 * starting over. The search runs backwards from the goal, so the robot's moving start only shifts the
 * heuristic (the k_m term).
 *   key(s) = [ min(g, rhs) + h(s_start, s) + k_m ,  min(g, rhs) ]
 *   rhs(s) = min over neighbours s' of ( c(s, s') + g(s') )
 */
KB.register("dstar-lite", (el) => {
  const NX = 36, NY = 22;
  const w = KB.ui(el, {
    height: 330,
    caption: "Dark cells are walls the robot already knows. Faint ones are still hidden from it.",
    controls: [
      { k: "sense", label: "Sensor radius [cells]", min: 1, max: 8, step: 1, value: 2 },
      { k: "layout", label: "Hidden walls", options: ["dead end", "maze", "random"], value: "dead end" },
      { k: "go", button: "Start robot" },
    ],
    onChange: () => reset(), onButton: () => { reset(); run(); },
  }, null);
  const id = (i, j) => j * NX + i, INF = Infinity;
  let truth, known, g, rhs, U, km, start, last, goal, trail, stats, path, anim;
  function layout() {
    truth = new Uint8Array(NX * NY);
    const r = KB.rng(5);
    if (w.p.layout === "dead end") { for (let j = 4; j < 18; j++) truth[id(24, j)] = 1; for (let i = 14; i < 25; i++) { truth[id(i, 4)] = 1; truth[id(i, 17)] = 1; } }
    else if (w.p.layout === "maze") { for (let x = 8; x < NX - 4; x += 6) { const gap = 2 + Math.floor(r() * (NY - 4)); for (let j = 0; j < NY; j++) if (Math.abs(j - gap) > 1) truth[id(x, j)] = 1; } }
    else for (let k = 0; k < NX * NY * 0.25; k++) truth[Math.floor(r() * NX * NY)] = 1;
    start = [2, 11]; goal = [33, 11]; truth[id(...start)] = truth[id(...goal)] = 0;
  }
  const h = (a, b) => Math.hypot(a[0] - b[0], a[1] - b[1]);
  const xy = (s) => [s % NX, (s / NX) | 0];
  function nb(s) { const [i, j] = xy(s), out = [];
    for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]]) { const a = i + di, b = j + dj;
      if (a >= 0 && b >= 0 && a < NX && b < NY) out.push([id(a, b), Math.hypot(di, dj), di, dj]); }
    return out; }
  const cost = (u, v, d) => (known[u] || known[v] ? INF : d);
  const keyOf = (s) => { const m = Math.min(g[s], rhs[s]); return [m + h(xy(s), start) + km, m]; };
  const kv = (k) => k[0] * 1e4 + k[1];
  const less = (a, b) => a[0] < b[0] - 1e-9 || (Math.abs(a[0] - b[0]) < 1e-9 && a[1] < b[1] - 1e-9);
  function push(s) { const k = keyOf(s); U.cur.set(s, kv(k)); U.h.push([s, k], kv(k)); }
  function top() { while (U.h.size) { const k = U.h.peekKey(), [s] = U.h.a[0][1]; if (U.cur.get(s) === k) return U.h.a[0][1]; U.h.pop(); } return null; }
  function update(u) {
    const gi = id(...goal);
    if (u !== gi) { let m = INF; nb(u).forEach(([v, d]) => { m = Math.min(m, cost(u, v, d) + g[v]); }); rhs[u] = m; }
    U.cur.delete(u); if (g[u] !== rhs[u]) push(u);
  }
  function computePath() {
    const si = id(...start); let n = 0;
    for (;;) {
      const t = top();
      if (!t || (!less(t[1], keyOf(si)) && rhs[si] === g[si])) break;
      const [u, kold] = t; U.h.pop(); U.cur.delete(u); n++;
      if (less(kold, keyOf(u))) push(u);
      else if (g[u] > rhs[u]) { g[u] = rhs[u]; nb(u).forEach(([p]) => update(p)); }
      else { g[u] = INF; update(u); nb(u).forEach(([p]) => update(p)); }
      if (n > 20000) break;
    }
    return n;
  }
  function astarCount() {   // how much a from-scratch A* would expand on the current known map
    const si = id(...start), gi = id(...goal), gg = new Float64Array(NX * NY).fill(INF), cl = new Uint8Array(NX * NY), H = new KB.Heap();
    gg[si] = 0; H.push(si, 0); let n = 0;
    while (H.size) { const c = H.pop(); if (cl[c]) continue; cl[c] = 1; n++; if (c === gi) break;
      nb(c).forEach(([v, d]) => { const cst = cost(c, v, d); if (gg[c] + cst < gg[v]) { gg[v] = gg[c] + cst; H.push(v, gg[v] + h(xy(v), goal)); } }); }
    return n;
  }
  function sense() {
    const changed = [];
    for (let s = 0; s < NX * NY; s++) if (truth[s] && !known[s] && h(xy(s), start) <= w.p.sense + 0.01) { known[s] = 1; changed.push(s); }
    return changed;
  }
  function planPath() { path = [id(...start)]; let s = path[0]; const gi = id(...goal);
    for (let k = 0; k < 400 && s !== gi; k++) { let best = -1, bv = INF; nb(s).forEach(([v, d]) => { const c = cost(s, v, d) + g[v]; if (c < bv) { bv = c; best = v; } });
      if (best < 0 || !isFinite(bv)) break; s = best; path.push(s); } }
  function reset() {
    if (anim) anim.stop();
    layout(); known = new Uint8Array(NX * NY); g = new Float64Array(NX * NY).fill(INF); rhs = new Float64Array(NX * NY).fill(INF);
    U = { h: new KB.Heap(), cur: new Map() }; km = 0; last = start.slice(); trail = [id(...start)];
    rhs[id(...goal)] = 0; push(id(...goal));
    sense();
    stats = { first: computePath(), repl: 0, replans: 0, astar: 0, done: false };
    stats.astar = stats.first; planPath(); draw();
  }
  function run() {
    let t = 0;
    anim = KB.loop(w, (dt) => {
      t += dt; if (t < 0.12) return true; t = 0;
      const si = id(...start);
      if (si === id(...goal) || !isFinite(g[si])) { stats.done = true; draw(); return false; }
      let best = -1, bv = INF; nb(si).forEach(([v, d]) => { const c = cost(si, v, d) + g[v]; if (c < bv) { bv = c; best = v; } });
      start = xy(best); trail.push(best);
      const ch = sense();
      if (ch.length) {
        km += h(last, start); last = start.slice();
        const touched = new Set(); ch.forEach((s) => { touched.add(s); nb(s).forEach(([v]) => touched.add(v)); });
        touched.forEach((u) => update(u));
        stats.repl += computePath(); stats.replans++; stats.astar += astarCount();
      }
      planPath(); draw(); return true;
    });
  }
  function draw() {
    const gr = w.frame(), { ctx, c } = gr;
    const v = KB.view({ x: 4, y: 4, w: gr.W - 8, h: gr.H - 8 }, [0, NX], [0, NY], true), cs = v.s;
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) {
      const s = id(i, j);
      ctx.fillStyle = known[s] ? c.fg : truth[s] ? "rgba(148,163,184,.28)" : c.grid;
      ctx.fillRect(v.X(i) + 0.5, v.Y(j + 1) + 0.5, cs - 1, cs - 1);
    }
    const ctr = (s) => [xy(s)[0] + 0.5, xy(s)[1] + 0.5];
    KB.path(ctx, v, path.map(ctr), c.line, 2, [5, 4]);
    KB.path(ctx, v, trail.map(ctr), c.acc, 3);
    ctx.strokeStyle = c.line; ctx.globalAlpha = 0.5; ctx.beginPath(); ctx.arc(v.X(start[0] + 0.5), v.Y(start[1] + 0.5), w.p.sense * cs, 0, 2 * Math.PI); ctx.stroke(); ctx.globalAlpha = 1;
    KB.dot(ctx, v, start[0] + 0.5, start[1] + 0.5, cs * 0.45, c.acc);
    ctx.fillStyle = c.green; ctx.fillRect(v.X(goal[0]), v.Y(goal[1] + 1), cs, cs);
    w.say(`<span style="color:${c.acc}">━</span> path driven &nbsp; <span style="color:${c.line}">- -</span> current plan &nbsp; ◯ sensor range<br>` +
      `first plan ${stats.first} expansions · ${stats.replans} replans cost D* Lite ${stats.repl} expansions in total, ` +
      `A* from scratch would need ${stats.astar - stats.first}${stats.done ? (isFinite(g[id(...start)]) ? " · goal reached" : " · no path exists") : ""}`);
  }
  reset();
});

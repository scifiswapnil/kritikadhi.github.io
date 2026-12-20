/* Space-time A* (after PythonRobotics PathPlanning/TimeBasedPathPlanning). Other robots move on known schedules.
 * Search over (cell, time): each step the robot may move to a neighbour or WAIT, and a state is blocked only if
 * another robot occupies that cell at that time (or the two would swap cells).
 *   f(x, y, t) = t + h(x, y),   h = Manhattan distance to the goal
 */
KB.register("space-time-astar", (el) => {
  const NX = 20, NY = 11, S = [0, 5], G = [19, 5];
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "mode", label: "Planner", options: ["Space-time A*", "Plain A* (ignores time)"], value: "Space-time A*" },
      { k: "n", label: "Moving robots", min: 1, max: 8, step: 1, value: 5 },
      { k: "speed", label: "Their speed [cells/step]", min: 1, max: 2, step: 1, value: 1 },
      { k: "play", button: "Play" },
    ],
    onChange: () => { plan(); play(); }, onButton: () => play(),
  }, null);
  const WALL = new Set(); for (let j = 0; j < NY; j++) if (j !== 2 && j !== 8) WALL.add(10 + j * NX);   // a wall with two doors
  // each mover patrols up and down a column
  const movers = () => Array.from({ length: w.p.n }, (_, i) => ({ x: [3, 6, 8, 12, 14, 16, 5, 17][i], y0: (i * 9) % NY, ph: i % 2 }));
  const at = (m, t) => { const span = 2 * (NY - 1), s = (m.y0 + t * w.p.speed + m.ph * (NY - 1)) % span; return [m.x, s < NY ? s : span - s]; };
  let res, t = 0, anim;
  function occupied(x, y, tt, ms) { return ms.some((m) => { const p = at(m, tt); return p[0] === x && p[1] === y; }); }
  function plan() {
    const ms = movers(), timed = w.p.mode === "Space-time A*", T = 120;
    const key = (x, y, tt) => (timed ? tt * NX * NY : 0) + y * NX + x;
    const H = new KB.Heap(), seen = new Set(), par = new Map(); let goal = null, exp = 0;
    H.push([S[0], S[1], 0], Math.abs(G[0] - S[0]) + Math.abs(G[1] - S[1]));
    while (H.size && exp < 60000) {
      const [x, y, tt] = H.pop(), k = key(x, y, tt); if (seen.has(k)) continue; seen.add(k); exp++;
      if (x === G[0] && y === G[1]) { goal = [x, y, tt]; break; }
      if (tt >= T) continue;
      for (const [dx, dy] of [[1, 0], [-1, 0], [0, 1], [0, -1], [0, 0]]) {
        if (!timed && !dx && !dy) continue;
        const a = x + dx, b = y + dy; if (a < 0 || b < 0 || a >= NX || b >= NY || WALL.has(b * NX + a)) continue;
        if (timed) {
          if (occupied(a, b, tt + 1, ms)) continue;
          if (ms.some((m) => { const p0 = at(m, tt), p1 = at(m, tt + 1); return p0[0] === a && p0[1] === b && p1[0] === x && p1[1] === y; })) continue;   // no swapping
        }
        const nk = key(a, b, tt + 1); if (seen.has(nk)) continue;
        if (!par.has(nk)) par.set(nk, [x, y, tt]);
        H.push([a, b, tt + 1], tt + 1 + Math.abs(G[0] - a) + Math.abs(G[1] - b));
      }
    }
    const path = []; if (goal) { let c = goal; while (c) { path.unshift(c); c = c[2] === 0 && c[0] === S[0] && c[1] === S[1] ? null : par.get(key(...c)); } }
    let hits = 0, waits = 0; path.forEach((p, i) => { if (occupied(p[0], p[1], i, ms)) hits++; if (i && p[0] === path[i - 1][0] && p[1] === path[i - 1][1]) waits++; });
    res = { path, ms, exp, hits, waits };
  }
  function play() { if (anim) anim.stop(); t = 0; let acc = 0; anim = KB.loop(w, (dt) => { acc += dt; if (acc > 0.25) { acc = 0; t++; } draw(); return t < res.path.length + 3; }); }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.view({ x: 4, y: 4, w: g.W - 8, h: g.H - 8 }, [0, NX], [0, NY], true), cs = v.s;
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) { ctx.fillStyle = WALL.has(j * NX + i) ? c.fg : c.grid; ctx.fillRect(v.X(i) + 0.5, v.Y(j + 1) + 0.5, cs - 1, cs - 1); }
    const step = Math.min(t, res.path.length - 1), ctr = (p) => [p[0] + 0.5, p[1] + 0.5];
    KB.path(ctx, v, res.path.map(ctr), "rgba(8,145,178,.35)", 3, [4, 4]);
    KB.path(ctx, v, res.path.slice(0, step + 1).map(ctr), c.line, 3);
    res.ms.forEach((m) => { const p = at(m, Math.min(t, res.path.length + 2)); ctx.fillStyle = c.red; ctx.fillRect(v.X(p[0]) + cs * 0.15, v.Y(p[1] + 1) + cs * 0.15, cs * 0.7, cs * 0.7); });
    ctx.fillStyle = c.acc; ctx.fillRect(v.X(G[0]), v.Y(G[1] + 1), cs, cs);
    if (res.path.length) { const p = res.path[step]; KB.dot(ctx, v, p[0] + 0.5, p[1] + 0.5, cs * 0.38, c.line); }
    const crash = res.path.length && occupied(res.path[step][0], res.path[step][1], step, res.ms);
    w.say(`<span style="color:${c.red}">■</span> other robots on known schedules · time step ${t} · ` +
      (res.path.length ? `${res.path.length - 1} steps, ${res.waits} waits, ${res.exp} states expanded` : "no path within the time budget") +
      (res.hits ? ` · <b style="color:#ef4444">${res.hits} collision${res.hits > 1 ? "s" : ""} on this path</b>` : " · collision free") + (crash ? " · <b>CRASH</b>" : ""));
  }
  plan(); play();
});

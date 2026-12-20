/* Planning in time on a grid (after PythonRobotics PathPlanning/TimeBasedPathPlanning).
 *  Priority planning (PriorityBasedPlanner): robots are planned one at a time in priority order with space-time A*;
 *    each finished path is written into a reservation table (cell, time) that later robots must avoid.
 *  Safe interval path planning (SafeInterval): instead of one search state per (cell, time), a state is
 *    (cell, safe interval): a maximal stretch of time when that cell is free. Far fewer states, same optimal arrival.
 * Usage: <div class="kb-widget" data-widget="multi-robot-grid"></div>
 */
KB.register("multi-robot-grid", (el) => {
  const NX = 17, NY = 9, T = 140;
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "mode", label: "Planner", options: ["Priority planning (3 robots)", "Safe intervals vs space-time A*"], value: "Priority planning (3 robots)" },
      { k: "order", label: "Priority order", options: ["Blue, violet, green", "Green, violet, blue"], value: "Blue, violet, green" },
      { k: "n", label: "Moving obstacles (safe-interval mode)", min: 1, max: 8, step: 1, value: 5 },
      { k: "play", button: "Play" },
    ],
    onChange: () => { plan(); play(); }, onButton: () => play(),
  }, null);
  // a wall down the middle with a single one-cell door: robots must take turns
  const WALL = new Set(); for (let j = 0; j < NY; j++) if (j !== 4) WALL.add(8 + j * NX);
  const ROBOTS = [{ s: [0, 1], g: [16, 7], col: "line" }, { s: [16, 4], g: [0, 4], col: "acc" }, { s: [0, 7], g: [16, 1], col: "green" }];
  const inside = (x, y) => x >= 0 && y >= 0 && x < NX && y < NY && !WALL.has(y * NX + x);
  const MOVES = [[1, 0], [-1, 0], [0, 1], [0, -1], [0, 0]];
  const hman = (x, y, g) => Math.abs(g[0] - x) + Math.abs(g[1] - y);
  let res, t = 0, anim;

  // ---- space-time A* against a blocked(x, y, t) test and a swap(x0, y0, x1, y1, t) test
  function stAstar(s, g, blocked, swap, goalFree) {
    const key = (x, y, tt) => (tt * NY + y) * NX + x;
    const H = new KB.Heap(), seen = new Set(), par = new Map(); let goal = null, exp = 0;
    H.push([s[0], s[1], 0], hman(s[0], s[1], g));
    while (H.size && exp < 200000) {
      const [x, y, tt] = H.pop(), k = key(x, y, tt); if (seen.has(k)) continue; seen.add(k); exp++;
      if (x === g[0] && y === g[1] && goalFree(tt)) { goal = [x, y, tt]; break; }
      if (tt >= T) continue;
      for (const [dx, dy] of MOVES) { const a = x + dx, b = y + dy; if (!inside(a, b) || blocked(a, b, tt + 1) || swap(x, y, a, b, tt)) continue;
        const nk = key(a, b, tt + 1); if (seen.has(nk)) continue; if (!par.has(nk)) par.set(nk, [x, y, tt]); H.push([a, b, tt + 1], tt + 1 + hman(a, b, g)); }
    }
    const path = []; if (goal) { let c = goal; while (c) { path.unshift([c[0], c[1]]); c = c[2] === 0 ? null : par.get(key(...c)); } }
    return { path, exp };
  }

  function planPriority() {
    const order = w.p.order.startsWith("Blue") ? [0, 1, 2] : [2, 1, 0];
    const res2 = []; const reserved = new Map(); // key "x,y,t" -> robot ; and parked goals
    const parked = []; // [x, y, fromT]
    const at = (p, tt) => p[Math.min(tt, p.length - 1)];
    for (const i of order) {
      const R = ROBOTS[i], done = res2.filter(Boolean);
      const blocked = (x, y, tt) => done.some((d) => { const p = at(d.path, tt); return p[0] === x && p[1] === y; });
      const swap = (x0, y0, x1, y1, tt) => done.some((d) => { const p0 = at(d.path, tt), p1 = at(d.path, tt + 1); return p0[0] === x1 && p0[1] === y1 && p1[0] === x0 && p1[1] === y0; });
      const goalFree = (tt) => { for (let k = tt; k <= T; k++) if (blocked(R.g[0], R.g[1], k)) return false; return true; };
      const r = stAstar(R.s, R.g, blocked, swap, goalFree);
      res2[i] = { ...r, i };
    }
    return { robots: res2, order, len: Math.max(...res2.map((r) => r.path.length)) };
  }

  // ---- moving obstacles patrolling columns, for the single-robot comparison
  const movers = () => Array.from({ length: w.p.n }, (_, i) => ({ x: [3, 5, 11, 13, 6, 14, 2, 15][i], y0: (i * 5) % NY, ph: i % 2 }));
  const mAt = (m, tt) => { const span = 2 * (NY - 1), s = (m.y0 + tt + m.ph * (NY - 1)) % span; return [m.x, s < NY ? s : span - s]; };

  function planSipp() {
    const ms = movers(), S = [0, 4], G = [16, 4];
    const occ = (x, y, tt) => ms.some((m) => { const p = mAt(m, tt); return p[0] === x && p[1] === y; });
    const swap = (x0, y0, x1, y1, tt) => ms.some((m) => { const p0 = mAt(m, tt), p1 = mAt(m, tt + 1); return p0[0] === x1 && p0[1] === y1 && p1[0] === x0 && p1[1] === y0; });
    const st = stAstar(S, G, occ, swap, () => true);
    // safe intervals per cell
    const SI = new Map();
    for (let y = 0; y < NY; y++) for (let x = 0; x < NX; x++) { if (!inside(x, y)) continue; const iv = []; let a = null;
      for (let tt = 0; tt <= T; tt++) { const f = !occ(x, y, tt); if (f && a === null) a = tt; if ((!f || tt === T) && a !== null) { iv.push([a, f ? tt : tt - 1]); a = null; } }
      SI.set(y * NX + x, iv); }
    let intervals = 0; SI.forEach((v) => (intervals += v.length));
    // A* over (cell, interval index) with earliest arrival time as g
    const H = new KB.Heap(), best = new Map(), par = new Map(); let exp = 0, goal = null;
    const k0 = `${S[1] * NX + S[0]}:0`; best.set(k0, 0); H.push([S[0], S[1], 0, 0], hman(S[0], S[1], G));
    while (H.size) {
      const [x, y, ii, tt] = H.pop(), k = `${y * NX + x}:${ii}`; if (best.get(k) < tt) continue; exp++;
      if (x === G[0] && y === G[1]) { goal = [x, y, ii, tt]; break; }
      const end = SI.get(y * NX + x)[ii][1];
      for (const [dx, dy] of MOVES.slice(0, 4)) { const a = x + dx, b = y + dy; if (!inside(a, b)) continue;
        SI.get(b * NX + a).forEach(([s0, s1], j) => {
          let ta = Math.max(tt + 1, s0);
          while (ta <= s1 && ta - 1 <= end && swap(x, y, a, b, ta - 1)) ta++;   // wait longer if leaving now would swap with an obstacle
          if (ta > s1 || ta - 1 > end) return;
          const nk = `${b * NX + a}:${j}`; if (best.has(nk) && best.get(nk) <= ta) return;
          best.set(nk, ta); par.set(nk, [x, y, ii, tt]); H.push([a, b, j, ta], ta + hman(a, b, G)); }); }
    }
    // expand to a per-step path (waits included)
    const path = []; if (goal) { const chain = []; let c = goal; while (c) { chain.unshift(c); c = par.get(`${c[1] * NX + c[0]}:${c[2]}`); }
      for (let i = 0; i < chain.length; i++) { const [x, y, , tt] = chain[i]; const next = chain[i + 1]; const until = next ? next[3] - 1 : tt;
        for (let k = tt; k <= until; k++) path[k] = [x, y]; } }
    for (let k = 0; k < path.length; k++) if (!path[k]) path[k] = path[k - 1];
    return { ms, st, sipp: { path, exp }, intervals, cells: SI.size, S, G };
  }

  function plan() { res = w.p.mode.startsWith("Priority") ? { kind: "pri", ...planPriority() } : { kind: "sipp", ...planSipp() }; }
  function play() { if (anim) anim.stop(); t = 0; let acc = 0; const len = res.kind === "pri" ? res.len : Math.max(res.sipp.path.length, res.st.path.length);
    anim = KB.loop(w, (dt) => { acc += dt; if (acc > 0.22) { acc = 0; t++; } draw(); return t < len + 3; }); }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.view({ x: 4, y: 4, w: g.W - 8, h: g.H - 8 }, [0, NX], [0, NY], true), cs = v.s;
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) { ctx.fillStyle = WALL.has(j * NX + i) ? c.fg : c.grid; ctx.fillRect(v.X(i) + 0.5, v.Y(j + 1) + 0.5, cs - 1, cs - 1); }
    const ctr = (p) => [p[0] + 0.5, p[1] + 0.5], at = (p, tt) => p[Math.min(tt, p.length - 1)];
    if (res.kind === "pri") {
      res.robots.forEach((r) => { const col = c[ROBOTS[r.i].col], R = ROBOTS[r.i];
        ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.strokeRect(v.X(R.g[0]) + 3, v.Y(R.g[1] + 1) + 3, cs - 6, cs - 6);
        KB.path(ctx, v, r.path.map(ctr), col, 2, [4, 4]); if (r.path.length) { const p = at(r.path, t); KB.dot(ctx, v, p[0] + 0.5, p[1] + 0.5, cs * 0.36, col); } });
      const names = ["blue", "violet", "green"];
      const waits = (p) => p.reduce((n, q, i) => n + (i && q[0] === p[i - 1][0] && q[1] === p[i - 1][1] ? 1 : 0), 0);
      w.say(`Planned in order: ${res.order.map((i) => names[i]).join(" → ")}. Each later robot treats the earlier ones' paths as moving obstacles.<br>` +
        res.order.map((i) => { const r = res.robots[i]; return r.path.length ? `${names[i]}: ${r.path.length - 1} steps (${waits(r.path)} waits)` : `${names[i]}: <b>no path</b>`; }).join(" · ") +
        ` · time ${t}. Swap the order: whoever goes first gets the door first.`);
    } else {
      res.ms.forEach((m) => { const p = mAt(m, t); ctx.fillStyle = c.red; ctx.fillRect(v.X(p[0]) + cs * 0.15, v.Y(p[1] + 1) + cs * 0.15, cs * 0.7, cs * 0.7); });
      ctx.fillStyle = c.acc; ctx.globalAlpha = 0.5; ctx.fillRect(v.X(res.G[0]), v.Y(res.G[1] + 1), cs, cs); ctx.globalAlpha = 1;
      KB.path(ctx, v, res.sipp.path.map(ctr), c.line, 2, [4, 4]);
      if (res.sipp.path.length) { const p = at(res.sipp.path, t); KB.dot(ctx, v, p[0] + 0.5, p[1] + 0.5, cs * 0.36, c.line); }
      const L1 = res.sipp.path.length - 1, L2 = res.st.path.length - 1;
      w.say(`Arrival time: safe intervals <b>${L1}</b> steps, space-time A* <b>${L2}</b> steps (both optimal). ` +
        `States expanded: safe intervals <b>${res.sipp.exp}</b> vs space-time A* <b>${res.st.exp}</b>.<br>` +
        `${res.cells} free cells hold only ${res.intervals} safe intervals, while space-time A* can visit every cell at every one of ${T} time steps.`);
    }
  }
  plan(); play();
});

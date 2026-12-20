/* RRT* variants from PythonRobotics PathPlanning: the same tree search with different "steer" functions,
 * a closed-loop check, and a batch-informed variant.
 *   Straight-line RRT*  : edges are straight segments                         (RRTStar)
 *   Dubins RRT*         : edges are Dubins curves (car that only drives forward)  (RRTDubins, RRTStarDubins)
 *   LQR-RRT*            : edges are the path an LQR controller drives            (LQRPlanner, LQRRRTStar)
 *   Closed-loop RRT*    : simulate a pure-pursuit car on each candidate path, keep the first that stays clear (ClosedLoopRRTStar)
 *   Batch informed RRT* : batches of samples inside the informed ellipse, searched as a graph (BatchInformedRRTStar)
 * Usage: <div class="kb-widget" data-widget="rrt-steering"></div>
 */
KB.register("rrt-steering", (el) => {
  const MODES = ["Straight-line RRT*", "Dubins RRT*", "LQR-RRT*", "Closed-loop RRT*", "Batch informed RRT*"];
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "mode", label: "Variant", options: MODES, value: "Dubins RRT*" },
      { k: "n", label: "Samples (batch mode: one batch per 120)", min: 100, max: 1500, step: 50, value: 600 },
      { k: "rho", label: "Turning radius (Dubins, closed loop) [m]", min: 0.5, max: 3, step: 0.1, value: 1.2 },
      { k: "seed", button: "New samples" },
    ],
    onButton: () => { seed++; run(); },
    onChange: () => run(),
  }, null);
  let seed = 3, res = null;
  const X = [0, 20], Y = [0, 12];
  const OBS = [[6, 3, 1.6], [6, 9, 1.6], [10, 6, 1.8], [14, 2.5, 1.5], [14, 9.5, 1.5], [16.8, 8.3, 0.9]];
  const S = { x: 1.5, y: 6, th: 0 }, G = { x: 18.5, y: 6, th: 0 };
  const TAU = 2 * Math.PI, mod = (a) => ((a % TAU) + TAU) % TAU;
  const free = (x, y, m = 0.2) => x > X[0] && x < X[1] && y > Y[0] && y < Y[1] && OBS.every(([ox, oy, r]) => Math.hypot(x - ox, y - oy) > r + m);
  const freePath = (pts) => pts.every((p) => free(p[0], p[1]));
  const seg = (a, b) => { const d = Math.hypot(b.x - a.x, b.y - a.y), n = Math.max(2, Math.ceil(d / 0.2)), out = [];
    for (let i = 0; i <= n; i++) out.push([a.x + ((b.x - a.x) * i) / n, a.y + ((b.y - a.y) * i) / n]); return out; };
  const plen = (pts) => { let s = 0; for (let i = 1; i < pts.length; i++) s += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]); return s; };

  /* ---- Dubins curves (six words, closed form) ---- */
  function dubins(q0, q1, rho) {
    const dx = q1.x - q0.x, dy = q1.y - q0.y, d = Math.hypot(dx, dy) / rho, th = Math.atan2(dy, dx);
    const a = mod(q0.th - th), b = mod(q1.th - th), sa = Math.sin(a), sb = Math.sin(b), ca = Math.cos(a), cb = Math.cos(b), cab = Math.cos(a - b);
    const out = [];
    let p2 = 2 + d * d - 2 * cab + 2 * d * (sa - sb);
    if (p2 >= 0) { const t1 = Math.atan2(cb - ca, d + sa - sb); out.push(["LSL", mod(-a + t1), Math.sqrt(p2), mod(b - t1)]); }
    p2 = 2 + d * d - 2 * cab + 2 * d * (sb - sa);
    if (p2 >= 0) { const t1 = Math.atan2(ca - cb, d - sa + sb); out.push(["RSR", mod(a - t1), Math.sqrt(p2), mod(-b + t1)]); }
    p2 = -2 + d * d + 2 * cab + 2 * d * (sa + sb);
    if (p2 >= 0) { const p = Math.sqrt(p2), t2 = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p); out.push(["LSR", mod(-a + t2), p, mod(-b + t2)]); }
    p2 = d * d - 2 + 2 * cab - 2 * d * (sa + sb);
    if (p2 >= 0) { const p = Math.sqrt(p2), t2 = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p); out.push(["RSL", mod(a - t2), p, mod(b - t2)]); }
    let tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8;
    if (Math.abs(tmp) <= 1) { const p = mod(TAU - Math.acos(tmp)), t = mod(a - Math.atan2(ca - cb, d - sa + sb) + p / 2); out.push(["RLR", t, p, mod(a - b - t + p)]); }
    tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8;
    if (Math.abs(tmp) <= 1) { const p = mod(TAU - Math.acos(tmp)), t = mod(-a - Math.atan2(ca - cb, d + sa - sb) + p / 2); out.push(["LRL", t, p, mod(b - a - t + p)]); }
    if (!out.length) return null;
    out.sort((u, v) => u[1] + u[2] + u[3] - (v[1] + v[2] + v[3]));
    const [word, ...ls] = out[0];
    const pts = [[q0.x, q0.y]]; let x = q0.x, y = q0.y, h = q0.th;
    for (let k = 0; k < 3; k++) {
      const L = ls[k] * rho, n = Math.max(1, Math.ceil(L / 0.15)), ds = L / n, typ = word[k];
      for (let i = 0; i < n; i++) {
        if (typ === "S") { x += ds * Math.cos(h); y += ds * Math.sin(h); }
        else { const s = typ === "L" ? 1 : -1, h2 = h + (s * ds) / rho; x += s * rho * (Math.sin(h2) - Math.sin(h)); y -= s * rho * (Math.cos(h2) - Math.cos(h)); h = h2; }
        pts.push([x, y]);
      }
    }
    return { pts, cost: (ls[0] + ls[1] + ls[2]) * rho, th: q1.th };
  }

  /* ---- LQR steering, exactly the PythonRobotics LQRPlanner model ---- */
  const DT = 0.1, A = [[DT, 1], [0, DT]], B = [[0], [1]];
  const K = (() => { const M = KB.M; let P = M.eye(2);
    for (let i = 0; i < 150; i++) { const BtPB = M.mul(M.mul(M.T(B), P), B)[0][0] + 1;
      const Pn = M.add(M.sub(M.mul(M.mul(M.T(A), P), A), M.scale(M.mul(M.mul(M.mul(M.mul(M.T(A), P), B), M.T(B)), M.mul(P, A)), 1 / BtPB)), M.eye(2));
      const diff = Math.max(...Pn.flat().map((v, j) => Math.abs(v - P.flat()[j]))); P = Pn; if (diff < 1e-6) break; }
    const BtPB = M.mul(M.mul(M.T(B), P), B)[0][0] + 1; return M.scale(M.mul(M.mul(M.T(B), P), A), 1 / BtPB)[0]; })();
  function lqrPath(a, b, maxLen = 1e9) {
    let ex = a.x - b.x, ey = a.y - b.y; const pts = [[a.x, a.y]]; let L = 0;
    for (let t = 0; t < 1000; t++) {
      const u = -(K[0] * ex + K[1] * ey); const nx = A[0][0] * ex + A[0][1] * ey, ny = A[1][0] * ex + A[1][1] * ey + u;
      ex = nx; ey = ny; const p = [ex + b.x, ey + b.y]; L += Math.hypot(p[0] - pts[pts.length - 1][0], p[1] - pts[pts.length - 1][1]); pts.push(p);
      if (Math.hypot(ex, ey) < 0.1 || L > maxLen) break;
    }
    return { pts, cost: L, x: pts[pts.length - 1][0], y: pts[pts.length - 1][1] };
  }

  /* ---- generic RRT* with a pluggable steer ---- */
  function rrtStar(steer, r, withHeading) {
    const nodes = [{ ...S, cost: 0, parent: -1, pts: [[S.x, S.y]] }];
    for (let i = 0; i < w.p.n; i++) {
      const q = r() < 0.1 ? { ...G } : { x: X[0] + r() * (X[1] - X[0]), y: Y[0] + r() * (Y[1] - Y[0]), th: r() * TAU };
      if (!free(q.x, q.y)) continue;
      let ni = 0, bd = Infinity; nodes.forEach((nd, j) => { const d = Math.hypot(nd.x - q.x, nd.y - q.y); if (d < bd) { bd = d; ni = j; } });
      // limit how far one edge reaches toward the sample
      const ext = 3.0;
      if (bd > ext) { const f = ext / bd; q.x = nodes[ni].x + (q.x - nodes[ni].x) * f; q.y = nodes[ni].y + (q.y - nodes[ni].y) * f; }
      // headed steering: aim the sample roughly away from its parent so curves do not loop back
      if (withHeading && q !== G && !(q.x === G.x && q.y === G.y)) q.th = Math.atan2(q.y - nodes[ni].y, q.x - nodes[ni].x) + (r() - 0.5) * 1.2;
      let e0 = steer(nodes[ni], q);
      if (withHeading) {   // headed steering: the closest node in distance is often a bad parent, so try the few nearest
        const near8 = nodes.map((nd, j) => [Math.hypot(nd.x - q.x, nd.y - q.y), j]).sort((a, b) => a[0] - b[0]).slice(0, 8);
        e0 = null;
        for (const [, j] of near8) { const e = steer(nodes[j], q); if (e && freePath(e.pts) && (!e0 || nodes[j].cost + e.cost < nodes[ni].cost + e0.cost)) { e0 = e; ni = j; } }
      }
      if (!e0 || !freePath(e0.pts)) continue;
      const end = { x: e0.x ?? q.x, y: e0.y ?? q.y, th: withHeading ? q.th : 0 };
      // choose the best parent among neighbours, then rewire
      const rad = Math.min(4, 12 * Math.sqrt(Math.log(nodes.length + 1) / (nodes.length + 1)));
      const near = []; nodes.forEach((nd, j) => { if (Math.hypot(nd.x - end.x, nd.y - end.y) < rad) near.push(j); });
      let best = { parent: ni, cost: nodes[ni].cost + e0.cost, pts: e0.pts };
      for (const j of near) { const e = steer(nodes[j], end); if (e && nodes[j].cost + e.cost < best.cost && freePath(e.pts)) best = { parent: j, cost: nodes[j].cost + e.cost, pts: e.pts }; }
      const k = nodes.push({ ...end, ...best }) - 1;
      for (const j of near) { if (j === best.parent) continue; const e = steer(nodes[k], nodes[j]);
        if (e && nodes[k].cost + e.cost < nodes[j].cost - 1e-6 && freePath(e.pts)) { nodes[j].parent = k; nodes[j].cost = nodes[k].cost + e.cost; nodes[j].pts = e.pts; } }
    }
    return nodes;
  }
  function goalCandidates(nodes, steer) {
    const out = [];
    nodes.forEach((nd, j) => { if (Math.hypot(nd.x - G.x, nd.y - G.y) < 3) { const e = steer(nd, G); if (e && freePath(e.pts)) out.push({ j, cost: nd.cost + e.cost, last: e.pts }); } });
    return out.sort((a, b) => a.cost - b.cost);
  }
  function trace(nodes, c) { let pts = c.last.slice(); let j = c.j; while (j >= 0) { pts = nodes[j].pts.concat(pts); j = nodes[j].parent; } return pts; }

  /* ---- closed loop: pure pursuit on a kinematic car ---- */
  function track(path) {
    const L = 1.0, maxSteer = Math.atan(L / w.p.rho), v = 1.5, dt = 0.05, look = 1.0;
    let x = S.x, y = S.y, th = S.th, idx = 0; const out = [[x, y]];
    for (let t = 0; t < 1500; t++) {
      while (idx < path.length - 1 && Math.hypot(path[idx][0] - x, path[idx][1] - y) < look) idx++;
      const [tx, ty] = path[idx]; const alpha = Math.atan2(ty - y, tx - x) - th;
      const delta = Math.max(-maxSteer, Math.min(maxSteer, Math.atan2(2 * L * Math.sin(alpha), look)));
      x += v * Math.cos(th) * dt; y += v * Math.sin(th) * dt; th += (v / L) * Math.tan(delta) * dt; out.push([x, y]);
      if (Math.hypot(G.x - x, G.y - y) < 0.4) break;
    }
    return out;
  }

  /* ---- batch informed: samples in the ellipse, graph search over them ---- */
  function batchInformed(r) {
    const batches = Math.max(1, Math.min(12, Math.round(w.p.n / 120))), cmin = Math.hypot(G.x - S.x, G.y - S.y), cx = (S.x + G.x) / 2, cy = (S.y + G.y) / 2;
    let best = Infinity, path = [], samples = [], log = [];
    for (let b = 0; b < batches; b++) {
      for (let i = 0; i < 100; i++) {
        let x, y;
        if (isFinite(best)) { const a = best / 2, bb = Math.sqrt(Math.max(0, best * best - cmin * cmin)) / 2; let u, v2; do { u = 2 * r() - 1; v2 = 2 * r() - 1; } while (u * u + v2 * v2 > 1); x = cx + a * u; y = cy + bb * v2; }
        else { x = X[0] + r() * (X[1] - X[0]); y = Y[0] + r() * (Y[1] - Y[0]); }
        if (free(x, y)) samples.push({ x, y, b });
      }
      if (isFinite(best)) samples = samples.filter((s) => Math.hypot(s.x - S.x, s.y - S.y) + Math.hypot(s.x - G.x, s.y - G.y) < best);
      const V = [S, G, ...samples], rad = 2.5;
      const dist = new Array(V.length).fill(Infinity), par = new Array(V.length).fill(-1), H = new KB.Heap(); dist[0] = 0; H.push(0, Math.hypot(G.x - S.x, G.y - S.y));
      const done = new Set();
      while (H.size) { const i = H.pop(); if (done.has(i)) continue; done.add(i); if (i === 1) break;
        V.forEach((q, j) => { if (done.has(j)) return; const d = Math.hypot(q.x - V[i].x, q.y - V[i].y); if (d > rad || dist[i] + d >= dist[j]) return;
          if (!freePath(seg(V[i], q))) return; dist[j] = dist[i] + d; par[j] = i; H.push(j, dist[j] + Math.hypot(G.x - q.x, G.y - q.y)); }); }
      if (dist[1] < best) { best = dist[1]; path = []; let j = 1; while (j >= 0) { path.unshift([V[j].x, V[j].y]); j = par[j]; } }
      log.push(best);
    }
    return { samples, path, best, log, batches, cmin };
  }

  function run() {
    const r = KB.rng(seed), m = w.p.mode;
    let steer, head = false;
    if (m === "Dubins RRT*" || m === "Closed-loop RRT*") { steer = (a, b) => dubins(a, b, w.p.rho); head = true; }
    else if (m === "LQR-RRT*") steer = (a, b) => lqrPath(a, b, 6);
    else steer = (a, b) => { const pts = seg(a, b); return { pts, cost: plen(pts) }; };
    if (m === "Batch informed RRT*") { res = { mode: m, bi: batchInformed(r) }; draw(); return; }
    const nodes = rrtStar(steer, r, head);
    const cands = goalCandidates(nodes, steer);
    let path = cands.length ? trace(nodes, cands[0]) : [], driven = null, tried = 0, rejected = [];
    if (m === "Closed-loop RRT*") {
      for (const c of cands.slice(0, 25)) { tried++; const p = trace(nodes, c), d = track(p);
        if (d.every((q) => free(q[0], q[1], 0.05)) && Math.hypot(d[d.length - 1][0] - G.x, d[d.length - 1][1] - G.y) < 0.5) { path = p; driven = d; break; }
        rejected.push(d); }
    }
    res = { mode: m, nodes, path, cost: path.length ? plen(path) : null, driven, tried, rejected };
    draw();
  }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.view({ x: 6, y: 6, w: g.W - 12, h: g.H - 12 }, X, Y, true);
    ctx.strokeStyle = c.faint; ctx.strokeRect(v.X(X[0]), v.Y(Y[1]), (X[1] - X[0]) * v.s, (Y[1] - Y[0]) * v.s);
    OBS.forEach(([x, y, rr]) => { ctx.fillStyle = c.fg; ctx.globalAlpha = 0.8; ctx.beginPath(); ctx.arc(v.X(x), v.Y(y), rr * v.s, 0, TAU); ctx.fill(); ctx.globalAlpha = 1; });
    let say = "";
    if (res.bi) {
      const b = res.bi, cols = [c.faint, c.line, c.acc, c.green, c.amber, c.pink];
      if (isFinite(b.best)) { const a = b.best / 2, bb = Math.sqrt(Math.max(0, b.best * b.best - b.cmin * b.cmin)) / 2;
        ctx.strokeStyle = c.acc; ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.ellipse(v.X((S.x + G.x) / 2), v.Y((S.y + G.y) / 2), a * v.s, bb * v.s, 0, 0, TAU); ctx.stroke(); ctx.setLineDash([]); }
      b.samples.forEach((s) => KB.dot(ctx, v, s.x, s.y, 2, cols[s.b % cols.length]));
      KB.path(ctx, v, b.path, c.red, 3);
      say = `${b.batches} batch${b.batches > 1 ? "es" : ""} of 100 samples. Path cost after each batch: ${b.log.map((x) => (isFinite(x) ? x.toFixed(1) : "–")).join(" → ")} m ` +
        `(straight-line lower bound ${b.cmin.toFixed(1)} m). After the first solution, new samples only come from inside the dashed ellipse, where a shorter path could exist.`;
    } else {
      ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
      res.nodes.forEach((nd) => { if (nd.parent < 0) return; ctx.strokeStyle = c.faint; ctx.globalAlpha = 0.45; ctx.beginPath();
        nd.pts.forEach((p, i) => (i ? ctx.lineTo(v.X(p[0]), v.Y(p[1])) : ctx.moveTo(v.X(p[0]), v.Y(p[1])))); ctx.stroke(); ctx.globalAlpha = 1; });
      (res.rejected || []).forEach((d) => KB.path(ctx, v, d, c.amber, 1.5, [3, 3]));
      KB.path(ctx, v, res.path, c.red, 3);
      if (res.driven) KB.path(ctx, v, res.driven, c.green, 2);
      const extra = {
        "Straight-line RRT*": "Straight edges: short, but a car could not drive the sharp corners.",
        "Dubins RRT*": `Every edge is a Dubins curve with turning radius ${w.p.rho} m, so the path is drivable by a car that only goes forward.`,
        "LQR-RRT*": "Every edge is the path an LQR controller produces driving to the sample (PythonRobotics LQRPlanner model), so edges curve smoothly.",
        "Closed-loop RRT*": res.driven ? `<span style="color:${c.green}">━</span> the pure-pursuit car's actual track. Tried ${res.tried} candidate path${res.tried > 1 ? "s" : ""}; ${res.rejected.length} rejected (dashed) because the driven track cut a corner into an obstacle.`
          : `No candidate path survived the closed-loop check (dashed tracks hit obstacles). Try a smaller turning radius or more samples.`,
      }[res.mode];
      say = `${res.nodes.length} tree nodes · ${res.cost ? `path length <b>${res.cost.toFixed(1)} m</b>` : "no path found yet"}. ${extra}`;
    }
    KB.pose(ctx, v, S.x, S.y, S.th, c.line, 10); KB.pose(ctx, v, G.x, G.y, G.th, c.acc, 10);
    w.say(say);
  }
  run();
});

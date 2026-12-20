/* Configuration space of a two-link arm (after PythonRobotics ArmNavigation/arm_obstacle_navigation).
 * A configuration q = (θ1, θ2) is in collision if either link touches an obstacle. Planning for the arm
 * in its workspace becomes planning for a single point in C-space; here A* on a grid that wraps at ±180°.
 *   elbow = l1 (cos θ1, sin θ1),   hand = elbow + l2 (cos(θ1+θ2), sin(θ1+θ2))
 */
KB.register("cspace-arm", (el) => {
  const N = 90, L1 = 1, L2 = 1;
  const w = KB.ui(el, {
    height: 330,
    caption: "Drag inside the C-space (right) to move the arm. The violet cross is the goal pose.",
    controls: [
      { k: "r", label: "Obstacle radius [m]", min: 0.05, max: 0.6, step: 0.01, value: 0.25 },
      { k: "ox", label: "Obstacle 1 x", min: -2, max: 2, step: 0.05, value: 1.1 },
      { k: "oy", label: "Obstacle 1 y", min: -2, max: 2, step: 0.05, value: 0.9 },
      { k: "plan", button: "Plan with A* and play" },
    ],
    onChange: () => { build(); path = null; draw(); }, onButton: () => plan(),
  }, null);
  let occ, q = [0.3, 0.4], qg = [2.4, -0.6], path = null, anim, views = {};
  const obstacles = () => [[w.p.ox, w.p.oy, w.p.r], [-1.5, 0.3, w.p.r], [0.2, -1.4, w.p.r]];
  const fk = (t1, t2) => { const e = [L1 * Math.cos(t1), L1 * Math.sin(t1)]; return [e, [e[0] + L2 * Math.cos(t1 + t2), e[1] + L2 * Math.sin(t1 + t2)]]; };
  const segHit = (a, b, [x, y, r]) => { const dx = b[0] - a[0], dy = b[1] - a[1], t = Math.max(0, Math.min(1, ((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy)));
    return Math.hypot(a[0] + t * dx - x, a[1] + t * dy - y) <= r; };
  const collide = (t1, t2) => { const [e, h] = fk(t1, t2); return obstacles().some((o) => segHit([0, 0], e, o) || segHit(e, h, o)); };
  const ang = (i) => -Math.PI + (2 * Math.PI * (i + 0.5)) / N, idx = (a) => ((Math.floor(((a + Math.PI) / (2 * Math.PI)) * N) % N) + N) % N;
  function build() { occ = new Uint8Array(N * N); for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) occ[j * N + i] = collide(ang(i), ang(j)) ? 1 : 0; }
  function plan() {
    if (anim) anim.stop();
    const s = idx(q[1]) * N + idx(q[0]), gl = idx(qg[1]) * N + idx(qg[0]);
    const g = new Float64Array(N * N).fill(Infinity), par = new Int32Array(N * N).fill(-1), cl = new Uint8Array(N * N), H = new KB.Heap();
    const hh = (c) => { let di = Math.abs((c % N) - (gl % N)), dj = Math.abs(((c / N) | 0) - ((gl / N) | 0)); di = Math.min(di, N - di); dj = Math.min(dj, N - dj); return Math.hypot(di, dj); };
    g[s] = 0; H.push(s, hh(s)); let exp = 0;
    while (H.size) { const c = H.pop(); if (cl[c]) continue; cl[c] = 1; exp++; if (c === gl) break;
      const ci = c % N, cj = (c / N) | 0;
      for (const [di, dj] of [[1, 0], [-1, 0], [0, 1], [0, -1], [1, 1], [1, -1], [-1, 1], [-1, -1]]) {
        const n = ((cj + dj + N) % N) * N + ((ci + di + N) % N); if (occ[n]) continue;
        const gc = g[c] + Math.hypot(di, dj); if (gc < g[n]) { g[n] = gc; par[n] = c; H.push(n, gc + hh(n)); } } }
    if (!isFinite(g[gl])) { path = []; draw(); w.say("No collision-free path: the goal is in a different free region of C-space."); return; }
    path = []; let c = gl; while (c !== s) { path.unshift([ang(c % N), ang((c / N) | 0)]); c = par[c]; } path.unshift(q.slice());
    let k = 0, acc = 0; const P = path;
    anim = KB.loop(w, (dt) => { acc += dt * 40; while (acc >= 1 && k < P.length - 1) { k++; acc -= 1; } q = P[k].slice(); draw(`A* expanded ${exp} cells · path ${P.length} steps`); return k < P.length - 1; });
  }
  function draw(msg) {
    const gr = w.frame(), { ctx, W, H, c } = gr, half = W / 2;
    const vw = KB.view({ x: 10, y: 10, w: half - 20, h: H - 30 }, [-2.2, 2.2], [-2.2, 2.2], true);
    const vc = KB.view({ x: half + 30, y: 10, w: half - 40, h: H - 30 }, [-Math.PI, Math.PI], [-Math.PI, Math.PI], true);
    views = { vw, vc };
    obstacles().forEach(([x, y, r]) => { ctx.fillStyle = c.faint; ctx.beginPath(); ctx.arc(vw.X(x), vw.Y(y), r * vw.s, 0, 2 * Math.PI); ctx.fill(); });
    const drawArm = (t1, t2, col, wd) => { const [e, h] = fk(t1, t2); KB.path(ctx, vw, [[0, 0], e, h], col, wd); KB.dot(ctx, vw, e[0], e[1], 3, col); KB.dot(ctx, vw, h[0], h[1], 3, col); };
    drawArm(qg[0], qg[1], c.acc, 2);
    const hit = collide(q[0], q[1]);
    drawArm(q[0], q[1], hit ? c.red : c.line, 4); KB.dot(ctx, vw, 0, 0, 4, c.fg);
    const cs = vc.s * (2 * Math.PI / N);
    for (let j = 0; j < N; j++) for (let i = 0; i < N; i++) { ctx.fillStyle = occ[j * N + i] ? c.faint : c.grid; ctx.fillRect(vc.X(ang(i)) - cs / 2, vc.Y(ang(j)) - cs / 2, cs + 0.5, cs + 0.5); }
    if (path && path.length) path.forEach((p, i) => i && Math.abs(p[0] - path[i - 1][0]) < 1 && Math.abs(p[1] - path[i - 1][1]) < 1 && KB.path(ctx, vc, [path[i - 1], p], c.line, 2));
    KB.dot(ctx, vc, q[0], q[1], 5, hit ? c.red : c.line);
    ctx.strokeStyle = c.acc; ctx.lineWidth = 2; const gx = vc.X(qg[0]), gy = vc.Y(qg[1]);
    ctx.beginPath(); ctx.moveTo(gx - 6, gy - 6); ctx.lineTo(gx + 6, gy + 6); ctx.moveTo(gx + 6, gy - 6); ctx.lineTo(gx - 6, gy + 6); ctx.stroke();
    ctx.fillStyle = c.muted; ctx.fillText("workspace (x, y)", 12, H - 6); ctx.fillText("C-space: θ1 →, θ2 ↑ (−180° … 180°)", half + 30, H - 6);
    w.say(msg || `θ1 = ${(q[0] * 180 / Math.PI).toFixed(0)}°, θ2 = ${(q[1] * 180 / Math.PI).toFixed(0)}° · ${hit ? "<b style='color:#ef4444'>in collision</b>" : "free"} · grey cells in C-space are configurations that hit an obstacle`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => views.vc, (kind, x, y) => {
    if ((kind === "down" || kind === "drag") && Math.abs(x) <= Math.PI && Math.abs(y) <= Math.PI) { if (anim) anim.stop(); q = [x, y]; path = null; draw(); }
  });
  build(); draw();
  new ResizeObserver(() => draw()).observe(w.canvas);
});

/* RRT* in joint space for an N-joint arm (after PythonRobotics ArmNavigation/rrt_star_seven_joint_arm_control,
 * shown here as a planar arm so it fits on screen). A node is a vector of joint angles q ∈ R^N; an edge is a
 * straight line in joint space, collision-checked by sampling the arm's links against the obstacles.
 * Usage: <div class="kb-widget" data-widget="arm-rrt"></div>
 */
KB.register("arm-rrt", (el) => {
  const w = KB.ui(el, {
    height: 320,
    controls: [
      { k: "n", label: "Joints", min: 2, max: 7, step: 1, value: 7 },
      { k: "iters", label: "Samples", min: 200, max: 5000, step: 100, value: 2500 },
      { k: "seed", button: "Plan again" },
    ],
    onButton: () => { seed++; plan(); }, onChange: () => plan(),
  }, null);
  let seed = 2, res = null, anim = null, tAnim = 0;
  const OBS = [[1.05, 1.0, 0.22], [-0.95, 1.2, 0.24], [0.05, 1.8, 0.16]], REACH = 2.0;
  const fk = (q) => { const L = REACH / q.length, pts = [[0, 0]]; let a = 0, x = 0, y = 0;
    q.forEach((qi) => { a += qi; x += L * Math.cos(a); y += L * Math.sin(a); pts.push([x, y]); }); return pts; };
  const segHit = (p, r) => OBS.some(([ox, oy, rr]) => { const dx = r[0] - p[0], dy = r[1] - p[1], L2 = dx * dx + dy * dy;
    const t = Math.max(0, Math.min(1, ((ox - p[0]) * dx + (oy - p[1]) * dy) / (L2 || 1))); return Math.hypot(p[0] + t * dx - ox, p[1] + t * dy - oy) < rr + 0.03; });
  const ok = (q) => { const P = fk(q); for (let i = 1; i < P.length; i++) { if (segHit(P[i - 1], P[i]) || P[i][1] < -0.05) return false; } return true; };
  const dist = (a, b) => Math.sqrt(a.reduce((s, v, i) => s + (v - b[i]) ** 2, 0));
  const edgeOk = (a, b) => { const n = Math.max(2, Math.ceil(dist(a, b) / 0.05)); for (let i = 1; i <= n; i++) if (!ok(a.map((v, j) => v + ((b[j] - v) * i) / n))) return false; return true; };

  function plan() {
    const N = w.p.n, r = KB.rng(seed * 31 + N);
    // start: arm folded to the right; goal: reaching up-left around the obstacles
    const start = Array.from({ length: N }, (_, i) => (i === 0 ? 0.15 : 0.12));
    const goal = Array.from({ length: N }, (_, i) => (i === 0 ? 2.95 : 0));
    const nodes = [{ q: start, parent: -1, cost: 0 }], step = 0.6;
    let best = -1;
    if (!ok(goal)) goal[0] = 2.9;
    res = null;
    for (let it = 0; it < w.p.iters || (best < 0 && it < 3 * w.p.iters); it++) {   // keep going (up to 3×) until a path exists
      const s = r() < 0.2 ? goal : Array.from({ length: N }, (_, i) => (i === 0 ? r() * Math.PI : (r() * 2 - 1) * 2.2));
      let ni = 0, bd = Infinity; nodes.forEach((nd, j) => { const d = dist(nd.q, s); if (d < bd) { bd = d; ni = j; } });
      const q = bd > step ? nodes[ni].q.map((v, j) => v + ((s[j] - v) * step) / bd) : s;
      if (!edgeOk(nodes[ni].q, q)) continue;
      const rad = Math.max(step * 1.5, 2.5 * Math.pow(Math.log(nodes.length + 1) / (nodes.length + 1), 1 / N));
      const near = []; nodes.forEach((nd, j) => { if (dist(nd.q, q) < rad) near.push(j); });
      let par = ni, cost = nodes[ni].cost + dist(nodes[ni].q, q);
      near.forEach((j) => { const cc = nodes[j].cost + dist(nodes[j].q, q); if (cc < cost && edgeOk(nodes[j].q, q)) { par = j; cost = cc; } });
      const k = nodes.push({ q, parent: par, cost }) - 1;
      near.forEach((j) => { const cc = cost + dist(q, nodes[j].q); if (cc < nodes[j].cost && edgeOk(q, nodes[j].q)) { nodes[j].parent = k; nodes[j].cost = cc; } });
      const dg = dist(q, goal);
      if (dg < 1e-9) { if (best < 0 || cost < nodes[best].cost) best = k; }
      else if (dg < 2.0 && (best < 0 || cost + dg < nodes[best].cost) && edgeOk(q, goal)) best = nodes.push({ q: goal.slice(), parent: k, cost: cost + dg }) - 1;
    }
    const path = []; let j = best; while (j >= 0) { path.unshift(nodes[j].q); j = nodes[j].parent; }
    // dense joint-space path for animation
    const dense = []; for (let i = 1; i < path.length; i++) { const n = Math.ceil(dist(path[i - 1], path[i]) / 0.04); for (let s = 0; s < n; s++) dense.push(path[i - 1].map((v, m) => v + ((path[i][m] - v) * s) / n)); }
    if (path.length) dense.push(path[path.length - 1]);
    res = { nodes, path, dense, start, goal, cost: best >= 0 ? nodes[best].cost : null, N };
    if (anim) anim.stop(); tAnim = 0;
    anim = KB.loop(w, (dt) => { tAnim += dt * 30; draw(); return res.dense.length > 0 && tAnim < res.dense.length + 30; });
    draw();
  }

  function drawArm(ctx, v, q, color, width, alpha = 1) {
    const P = fk(q); ctx.globalAlpha = alpha; KB.path(ctx, v, P, color, width); P.forEach((p) => KB.dot(ctx, v, p[0], p[1], width * 0.9, color)); ctx.globalAlpha = 1;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.view({ x: 6, y: 6, w: g.W - 12, h: g.H - 12 }, [-2.2, 2.2], [-0.2, 2.2], true);
    KB.path(ctx, v, [[-2.2, 0], [2.2, 0]], c.faint, 2);
    OBS.forEach(([x, y, rr]) => { ctx.fillStyle = c.fg; ctx.globalAlpha = 0.8; ctx.beginPath(); ctx.arc(v.X(x), v.Y(y), rr * v.s, 0, 2 * Math.PI); ctx.fill(); ctx.globalAlpha = 1; });
    // tree, shown as the end-effector positions of each node
    res.nodes.forEach((nd) => { if (nd.parent < 0) return; const a = fk(res.nodes[nd.parent].q).pop(), b = fk(nd.q).pop(); KB.path(ctx, v, [a, b], c.grid, 1); });
    KB.path(ctx, v, res.dense.map((q) => fk(q).pop()), c.red, 2);
    drawArm(ctx, v, res.start, c.faint, 2, 0.6); drawArm(ctx, v, res.goal, c.acc, 2, 0.6);
    if (res.dense.length) drawArm(ctx, v, res.dense[Math.min(res.dense.length - 1, Math.floor(tAnim))], c.line, 3);
    w.say(`${res.N}-joint arm, ${res.nodes.length} tree nodes in ${res.N}-D joint space. Grey lines: where the hand goes along each tree edge. ` +
      (res.cost ? `<span style="color:${c.red}">━</span> hand path of the solution, joint-space length ${res.cost.toFixed(2)} rad.` : `<b>No path yet</b>: add samples.`) +
      `<br>More joints make the arm more flexible but the space to search much bigger: ${res.N} angles per sample.`);
  }
  plan();
});

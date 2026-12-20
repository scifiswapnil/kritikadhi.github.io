/* Dynamic window approach (after PythonRobotics PathPlanning/DynamicWindowApproach).
 * Every control cycle: list the speeds (v, ω) reachable within one cycle given acceleration limits
 * (the dynamic window), roll each out for a short horizon, and pick the one with the lowest cost
 *   J(v, ω) = α·heading_error + β·(1 / clearance) + γ·(v_max − v)
 */
KB.register("dwa", (el) => {
  const dt = 0.1, HOR = 2.5, VMAX = 1.0, WMAX = 40 * Math.PI / 180, AV = 0.4, AW = 60 * Math.PI / 180, RAD = 0.5;
  const OB = [[-1, -1], [0, 2], [4, 2], [5, 4], [5, 5], [5, 6], [5, 9], [8, 9], [7, 9], [8, 10], [9, 11], [12, 13], [12, 12], [15, 15], [13, 13], [3, 7], [9, 6], [10, 4], [2, 4.5]];
  const GOAL = [10, 10];
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "a", label: "Heading weight α", min: 0, max: 1, step: 0.01, value: 0.15 },
      { k: "b", label: "Clearance weight β", min: 0, max: 3, step: 0.05, value: 1 },
      { k: "g", label: "Speed weight γ", min: 0, max: 3, step: 0.05, value: 1 },
      { k: "go", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  let S, anim;
  const mv = (x, v, om) => [x[0] + v * Math.cos(x[2]) * dt, x[1] + v * Math.sin(x[2]) * dt, x[2] + om * dt];
  function reset() {
    S = { x: [0, 0, Math.PI / 8], v: 0, om: 0, trail: [[0, 0]], cands: [], best: null, k: 0, done: "" };
    if (!anim || !anim.running) anim = KB.loop(w, () => { step(); draw(); return !S.done; });
  }
  function rollout(v, om) { let x = S.x.slice(); const tr = [x]; for (let t = 0; t < HOR; t += dt) { x = mv(x, v, om); tr.push(x); } return tr; }
  function step() {
    const vlo = Math.max(0, S.v - AV * dt), vhi = Math.min(VMAX, S.v + AV * dt), wlo = Math.max(-WMAX, S.om - AW * dt), whi = Math.min(WMAX, S.om + AW * dt);
    let best = null; S.cands = [];
    for (let v = vlo; v <= vhi + 1e-9; v += (vhi - vlo) / 6 || 1) for (let om = wlo; om <= whi + 1e-9; om += (whi - wlo) / 12 || 1) {
      const tr = rollout(v, om), end = tr[tr.length - 1];
      let clear = Infinity; tr.forEach((p) => OB.forEach((o) => { clear = Math.min(clear, Math.hypot(p[0] - o[0], p[1] - o[1])); }));
      if (clear <= RAD) { S.cands.push({ tr, bad: true }); continue; }
      const head = Math.abs(KB.wrap(Math.atan2(GOAL[1] - end[1], GOAL[0] - end[0]) - end[2]));
      const J = w.p.a * head + w.p.b / clear + w.p.g * (VMAX - v);
      const cnd = { tr, v, om, J }; S.cands.push(cnd); if (!best || J < best.J) best = cnd;
    }
    S.best = best;
    if (!best) { S.v = Math.max(0, S.v - AV * dt); S.done = S.v === 0 ? "stopped: every option collides" : ""; return; }
    S.v = best.v; S.om = best.om;
    // stuck guard (as in PythonRobotics): if we have stopped, spin to look for a way out
    if (Math.abs(best.v) < 1e-3 && Math.abs(S.v) < 1e-3) { S.om = -WMAX; S.stuck = (S.stuck || 0) + 1; } S.x = mv(S.x, S.v, S.om); S.trail.push(S.x.slice(0, 2)); S.k++;
    if (Math.hypot(S.x[0] - GOAL[0], S.x[1] - GOAL[1]) < RAD) S.done = "goal reached";
    else if (S.k > 1500) S.done = "gave up";
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-2, 14], [-2, 14], { equal: true, nolabels: true });
    OB.forEach((o) => { ctx.fillStyle = c.fg; ctx.beginPath(); ctx.arc(v.X(o[0]), v.Y(o[1]), 0.2 * v.s, 0, 2 * Math.PI); ctx.fill(); });
    S.cands.forEach((cd) => KB.path(ctx, v, cd.tr, cd.bad ? "rgba(239,68,68,.35)" : "rgba(124,58,237,.25)", 1));
    if (S.best) KB.path(ctx, v, S.best.tr, c.green, 2.5);
    KB.path(ctx, v, S.trail, c.line, 2.2);
    ctx.strokeStyle = c.line; ctx.beginPath(); ctx.arc(v.X(S.x[0]), v.Y(S.x[1]), RAD * v.s, 0, 2 * Math.PI); ctx.stroke();
    KB.pose(ctx, v, S.x[0], S.x[1], S.x[2], c.line, 10);
    KB.dot(ctx, v, GOAL[0], GOAL[1], 6, c.red);
    w.say(`<span style="color:#7c3aed">━</span> candidate rollouts in the dynamic window &nbsp; <span style="color:#ef4444">━</span> would collide &nbsp; <span style="color:${c.green}">━</span> chosen<br>` +
      `t = ${(S.k * dt).toFixed(1)} s · v = ${S.v.toFixed(2)} m/s · ω = ${(S.om * 180 / Math.PI).toFixed(0)} °/s${S.done ? " · " + S.done : ""}`);
  }
  reset();
});

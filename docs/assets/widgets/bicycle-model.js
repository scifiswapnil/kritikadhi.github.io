/* Kinematic bicycle model (after the steering motion model notes in PythonRobotics docs/modules/12_appendix).
 * Lump each axle's two wheels into one. With the reference point at the rear axle:
 *   ẋ = v cos θ,  ẏ = v sin θ,  θ̇ = v tan δ / L,   turning radius R = L / tan δ
 * With the reference at the centre of gravity (distance l_r from the rear axle) the body slips sideways by
 *   β = atan( l_r tan δ / L ),   ẋ = v cos(θ + β),  ẏ = v sin(θ + β),  θ̇ = v cos β tan δ / L
 */
KB.register("bicycle-model", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "delta", label: "Steering angle δ [deg]", min: -40, max: 40, step: 1, value: 20 },
      { k: "L", label: "Wheelbase L [m]", min: 1, max: 4, step: 0.1, value: 2.7 },
      { k: "v", label: "Speed v [m/s]", min: -5, max: 10, step: 0.5, value: 4 },
      { k: "lr", label: "CoG distance from rear axle l_r [m]", min: 0, max: 4, step: 0.1, value: 1.3 },
      { k: "reset", button: "Reset position" },
    ],
    onButton: () => { S = { x: 0, y: -4, th: 0, trail: [] }; },
  }, null);
  let S = { x: 0, y: -4, th: 0, trail: [] };
  KB.loop(w, (dt) => {
    const d = (w.p.delta * Math.PI) / 180, L = w.p.L;
    S.x += w.p.v * Math.cos(S.th) * dt; S.y += w.p.v * Math.sin(S.th) * dt; S.th += (w.p.v * Math.tan(d) / L) * dt;
    S.trail.push([S.x, S.y]); if (S.trail.length > 600) S.trail.shift();
    if (Math.abs(S.x) > 40 || Math.abs(S.y) > 40) S = { x: 0, y: -4, th: 0, trail: [] };
    draw(); return true;
  });
  function draw() {
    const g = w.frame(), { ctx, c } = g, d = (w.p.delta * Math.PI) / 180, L = w.p.L, lr = Math.min(w.p.lr, L);
    const v = KB.view({ x: 4, y: 4, w: g.W - 8, h: g.H - 8 }, [S.x - 14, S.x + 14], [S.y - 9, S.y + 9], true);
    // ground grid that scrolls with the car
    ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
    for (let gx = Math.floor(S.x - 15); gx < S.x + 15; gx += 2) { ctx.beginPath(); ctx.moveTo(v.X(gx), v.Y(S.y - 10)); ctx.lineTo(v.X(gx), v.Y(S.y + 10)); ctx.stroke(); }
    for (let gy = Math.floor(S.y - 10); gy < S.y + 10; gy += 2) { ctx.beginPath(); ctx.moveTo(v.X(S.x - 15), v.Y(gy)); ctx.lineTo(v.X(S.x + 15), v.Y(gy)); ctx.stroke(); }
    KB.path(ctx, v, S.trail, c.acc, 2);
    const c0 = Math.cos(S.th), s0 = Math.sin(S.th), W = (q) => [S.x + q[0] * c0 - q[1] * s0, S.y + q[0] * s0 + q[1] * c0];
    // ICR: on the rear-axle line, at distance R = L / tan δ
    if (Math.abs(d) > 0.01) {
      const R = L / Math.tan(d), icr = W([0, R]);
      KB.path(ctx, v, [W([0, 0]), icr], c.faint, 1, [4, 4]); KB.path(ctx, v, [W([L, 0]), icr], c.faint, 1, [4, 4]);
      KB.dot(ctx, v, icr[0], icr[1], 4, c.red); KB.label(ctx, v, icr[0], icr[1], "ICR", c.red);
      ctx.strokeStyle = "rgba(239,68,68,.35)"; ctx.setLineDash([2, 4]); ctx.beginPath(); ctx.arc(v.X(icr[0]), v.Y(icr[1]), Math.abs(R) * v.s, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]);
    }
    const body = [[-0.8, -0.9], [L + 0.9, -0.9], [L + 0.9, 0.9], [-0.8, 0.9]].map(W);
    ctx.fillStyle = "rgba(8,145,178,.15)"; ctx.strokeStyle = c.line; ctx.lineWidth = 1.5; ctx.beginPath(); body.forEach((p, i) => (i ? ctx.lineTo(v.X(p[0]), v.Y(p[1])) : ctx.moveTo(v.X(p[0]), v.Y(p[1])))); ctx.closePath(); ctx.fill(); ctx.stroke();
    const wheel = (cx, cy, ang) => { const p = W([cx, cy]), a = S.th + ang, h = 0.4; KB.path(ctx, v, [[p[0] - h * Math.cos(a), p[1] - h * Math.sin(a)], [p[0] + h * Math.cos(a), p[1] + h * Math.sin(a)]], c.fg, 5); };
    wheel(0, 0.75, 0); wheel(0, -0.75, 0); wheel(L, 0.75, d); wheel(L, -0.75, d);
    KB.path(ctx, v, [W([0, 0]), W([L, 0])], c.line, 2, [3, 3]);
    const beta = Math.atan((lr * Math.tan(d)) / L), cg = W([lr, 0]);
    KB.dot(ctx, v, cg[0], cg[1], 4, c.amber);
    const vlen = 0.4 * Math.abs(w.p.v) + 0.5, va = S.th + beta;
    KB.path(ctx, v, [cg, [cg[0] + vlen * Math.cos(va), cg[1] + vlen * Math.sin(va)]], c.amber, 2);
    const R = Math.abs(d) > 0.01 ? L / Math.tan(Math.abs(d)) : Infinity;
    w.say(`turning radius R = L/tan δ = ${isFinite(R) ? R.toFixed(2) + " m" : "∞ (straight)"} · yaw rate ${(((w.p.v * Math.tan(d)) / L) * 180 / Math.PI).toFixed(1)} °/s · ` +
      `slip angle at the CoG β = ${((beta * 180) / Math.PI).toFixed(1)}° (<span style="color:${c.amber}">orange arrow</span> = CoG velocity direction)`);
  }
});

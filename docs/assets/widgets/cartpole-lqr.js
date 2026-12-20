/* LQR balancing an inverted pendulum on a cart (after PythonRobotics InvertedPendulum/inverted_pendulum_lqr_control).
 * Linearise about upright, discretise, then solve the discrete Riccati equation by iteration:
 *   P = Q + AᵀPA − AᵀPB (R + BᵀPB)⁻¹ BᵀPA,     K = (R + BᵀPB)⁻¹ BᵀPA,     u = −K x
 * The simulation itself uses the full nonlinear cart-pole equations.
 */
KB.register("cartpole-lqr", (el) => {
  const Mc = 1.0, mp = 0.3, l = 2.0, g = 9.81, dt = 0.01, { M } = KB;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "qx", label: "Q weight on cart position", min: 0.01, max: 100, step: 0.01, value: 1 },
      { k: "qth", label: "Q weight on pole angle", min: 0.1, max: 500, step: 0.1, value: 10 },
      { k: "r", label: "R weight on force", min: 0.001, max: 10, step: 0.001, value: 0.1 },
      { k: "th0", label: "Start angle [deg]", min: -30, max: 30, step: 1, value: 10 },
      { k: "umax", label: "Force limit [N]", min: 2, max: 100, step: 1, value: 50 },
      { k: "push", button: "Push the pole" },
      { k: "reset", button: "Restart" },
    ],
    onChange: () => reset(), onButton: (b) => { if (b === "push") S.x[3] += 0.6; else reset(); },
  }, null);
  const A = M.add(M.eye(4), M.scale([[0, 1, 0, 0], [0, 0, -mp * g / Mc, 0], [0, 0, 0, 1], [0, 0, g * (Mc + mp) / (l * Mc), 0]], dt));
  const B = M.scale([[0], [1 / Mc], [0], [-1 / (l * Mc)]], dt);
  let S, K, anim;
  function dlqr(Q, R) {
    let P = Q;
    for (let i = 0; i < 3000; i++) {
      const BtP = M.mul(M.T(B), P), G = M.add([[R]], M.mul(BtP, B)), Kk = M.mul(M.inv(G), M.mul(BtP, A));
      const Pn = M.add(Q, M.sub(M.mul(M.mul(M.T(A), P), A), M.mul(M.mul(M.T(A), M.mul(P, B)), Kk)));
      const d = Math.max(...Pn.flat().map((v, j) => Math.abs(v - P.flat()[j]))); P = Pn; if (d < 1e-9) break;
    }
    return M.mul(M.inv(M.add([[R]], M.mul(M.mul(M.T(B), P), B))), M.mul(M.mul(M.T(B), P), A))[0];
  }
  function reset() {
    K = dlqr([[w.p.qx, 0, 0, 0], [0, 0.1, 0, 0], [0, 0, w.p.qth, 0], [0, 0, 0, 0.1]], w.p.r);
    S = { x: [0, 0, (w.p.th0 * Math.PI) / 180, 0], t: 0, hist: [], fell: false };
    if (!anim || !anim.running) anim = KB.loop(w, (fdt) => { for (let t = 0; t < Math.max(fdt, 0.016); t += dt) step(); draw(); return true; });
  }
  function step() {
    if (S.fell) return;
    const [x, v, th, om] = S.x;
    let u = -(K[0] * x + K[1] * v + K[2] * th + K[3] * om); u = Math.max(-w.p.umax, Math.min(w.p.umax, u));
    const s = Math.sin(th), c = Math.cos(th);
    const xdd = (u - mp * g * s * c + mp * l * om * om * s) / (Mc + mp * s * s), thdd = (g * s - xdd * c) / l;
    S.x = [x + v * dt, v + xdd * dt, th + om * dt, om + thdd * dt]; S.t += dt;
    if (Math.abs(S.x[2]) > Math.PI / 2) S.fell = true;
    if (Math.round(S.t / dt) % 3 === 0) { S.hist.push([S.t, S.x[0], S.x[2], u]); if (S.hist.length > 400) S.hist.shift(); }
  }
  function draw() {
    const gr = w.frame(), { ctx, W, H, c } = gr, [x, , th] = S.x;
    const v = KB.view({ x: 10, y: 10, w: W * 0.55 - 20, h: H - 20 }, [x - 4, x + 4], [-0.8, 2.6], true);
    KB.path(ctx, v, [[x - 6, 0], [x + 6, 0]], c.faint, 2);
    for (let k = Math.floor(x - 6); k < x + 6; k++) KB.path(ctx, v, [[k, 0], [k, -0.15]], c.faint, 1);
    ctx.fillStyle = c.line; ctx.fillRect(v.X(x - 0.5), v.Y(0.45), v.s, 0.4 * v.s);
    const tip = [x + l * Math.sin(th), 0.45 + l * Math.cos(th)];
    KB.path(ctx, v, [[x, 0.45], tip], c.fg, 4); KB.dot(ctx, v, tip[0], tip[1], 8, c.acc);
    const pv = KB.view({ x: W * 0.58, y: 20, w: W * 0.4, h: H - 50 }, [S.hist.length ? S.hist[0][0] : 0, Math.max(4, S.t)], [-1.2, 1.2]);
    ctx.strokeStyle = c.grid; ctx.strokeRect(pv.box.x, pv.box.y, pv.box.w, pv.box.h); KB.path(ctx, pv, [[pv.xr[0], 0], [pv.xr[1], 0]], c.grid, 1);
    KB.path(ctx, pv, S.hist.map((q) => [q[0], q[2]]), c.acc, 1.8);
    KB.path(ctx, pv, S.hist.map((q) => [q[0], q[1] / 5]), c.line, 1.8);
    KB.path(ctx, pv, S.hist.map((q) => [q[0], q[3] / w.p.umax]), c.amber, 1.2);
    ctx.fillStyle = c.muted; ctx.fillText("θ [rad]  ·  x / 5 [m]  ·  u / limit", pv.box.x, 12);
    w.say(`<span style="color:${c.acc}">━</span> pole angle &nbsp; <span style="color:${c.line}">━</span> cart position &nbsp; <span style="color:${c.amber}">━</span> force · ` +
      `K = [${K.map((k) => k.toFixed(2)).join(", ")}]${S.fell ? " · <b>the pole fell</b> (force limit too low or start angle too large)" : ""}`);
  }
  reset();
});

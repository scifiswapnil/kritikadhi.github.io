/* Model predictive control of the cart-pole with a force limit (after PythonRobotics
 * InvertedPendulum/inverted_pendulum_mpc_control). Every 0.05 s, solve
 *   min_U  Σ_{k=1..N} x_kᵀ Q x_k + u_kᵀ R u_k     s.t.  x_{k+1} = A x_k + B u_k,  |u_k| ≤ u_max
 * Writing X = Φ x₀ + Γ U turns it into a small quadratic program in U, solved here by projected gradient
 * descent (warm-started from the last solution). Apply only u₀, then repeat with fresh measurements.
 */
KB.register("cartpole-mpc", (el) => {
  const Mc = 1.0, mp = 0.3, l = 2.0, g = 9.81, dt = 0.01, Ts = 0.05, { M } = KB;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "mode", label: "Controller", options: ["MPC", "LQR with clipping"], value: "MPC" },
      { k: "N", label: "Horizon N (steps of 0.05 s)", min: 5, max: 60, step: 1, value: 30 },
      { k: "umax", label: "Force limit [N]", min: 2, max: 30, step: 0.5, value: 4 },
      { k: "th0", label: "Start angle [deg]", min: -25, max: 25, step: 1, value: 15 },
      { k: "reset", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  const Ac = [[0, 1, 0, 0], [0, 0, -mp * g / Mc, 0], [0, 0, 0, 1], [0, 0, g * (Mc + mp) / (l * Mc), 0]], Bc = [[0], [1 / Mc], [0], [-1 / (l * Mc)]];
  const A = M.add(M.eye(4), M.scale(Ac, Ts)), B = M.scale(Bc, Ts), Q = [[1, 0, 0, 0], [0, 0.1, 0, 0], [0, 0, 30, 0], [0, 0, 0, 1]], R = 0.01;
  let S, P, anim;
  function build(N) {
    const Phi = [], Gam = []; let Ak = M.eye(4); const pw = [M.eye(4)];
    for (let k = 1; k <= N; k++) { Ak = M.mul(A, Ak); pw.push(Ak); Phi.push(Ak); }
    for (let k = 0; k < N; k++) { const row = []; for (let j = 0; j < N; j++) row.push(j <= k ? M.mul(pw[k - j], B) : [[0], [0], [0], [0]]); Gam.push(row); }
    // H = Γᵀ Q̄ Γ + R I, F = Γᵀ Q̄ Φ  (blocks flattened)
    const H = M.zeros(N, N), F = Array.from({ length: N }, () => [0, 0, 0, 0]);
    for (let k = 0; k < N; k++) for (let i = 0; i < N; i++) { const QG = M.mul(Q, Gam[k][i]);
      for (let j = 0; j < N; j++) H[i][j] += M.mul(M.T(Gam[k][j]), QG)[0][0];
      const QP = M.mul(M.T(Gam[k][i]), M.mul(Q, Phi[k]))[0]; for (let d = 0; d < 4; d++) F[i][d] += QP[d]; }
    for (let i = 0; i < N; i++) H[i][i] += R;
    let v = new Array(N).fill(1), L = 1;   // largest eigenvalue by power iteration, for the step size
    for (let it = 0; it < 60; it++) { const hv = H.map((r) => r.reduce((s, a, j) => s + a * v[j], 0)); L = Math.hypot(...hv); v = hv.map((x) => x / L); }
    return { H, F, L, Phi, Gam, N };
  }
  function solve(x0) {
    const { H, F, L, N } = P, f = F.map((r) => r.reduce((s, a, d) => s + a * x0[d], 0));
    let U = S.U && S.U.length === N ? [...S.U.slice(1), S.U[N - 1]] : new Array(N).fill(0);
    for (let it = 0; it < 150; it++) {
      const gr = H.map((r, i) => r.reduce((s, a, j) => s + a * U[j], 0) + f[i]);
      U = U.map((u, i) => Math.max(-w.p.umax, Math.min(w.p.umax, u - gr[i] / L)));
    }
    return U;
  }
  let Klqr = null;
  function lqrGain() {
    let Pm = Q; for (let i = 0; i < 2000; i++) { const BtP = M.mul(M.T(B), Pm), G = R + M.mul(BtP, B)[0][0], K = M.scale(M.mul(BtP, A), 1 / G); Pm = M.add(Q, M.sub(M.mul(M.mul(M.T(A), Pm), A), M.mul(M.mul(M.T(A), M.mul(Pm, B)), K))); }
    const BtP = M.mul(M.T(B), Pm); return M.scale(M.mul(BtP, A), 1 / (R + M.mul(BtP, B)[0][0]))[0];
  }
  function reset() {
    P = build(w.p.N); Klqr = Klqr || lqrGain();
    S = { x: [0, 0, (w.p.th0 * Math.PI) / 180, 0], t: 0, u: 0, U: null, pred: [], hist: [], fell: false, nextCtl: 0 };
    if (!anim || !anim.running) anim = KB.loop(w, (fdt) => { for (let t = 0; t < Math.max(fdt, 0.016); t += dt) step(); draw(); return true; });
  }
  function step() {
    if (S.fell) return;
    if (S.t >= S.nextCtl - 1e-9) {
      S.nextCtl += Ts;
      if (w.p.mode === "MPC") { S.U = solve(S.x); S.u = S.U[0];
        S.pred = []; let xp = S.x.slice(); for (let k = 0; k < P.N; k++) { xp = M.flat(M.add(M.mul(A, M.col(xp)), M.scale(B, S.U[k]))); S.pred.push([S.t + (k + 1) * Ts, xp[2]]); } }
      else { S.u = Math.max(-w.p.umax, Math.min(w.p.umax, -Klqr.reduce((s, k, i) => s + k * S.x[i], 0))); S.pred = []; }
    }
    const [x, v, th, om] = S.x, s = Math.sin(th), c = Math.cos(th), u = S.u;
    const xdd = (u - mp * g * s * c + mp * l * om * om * s) / (Mc + mp * s * s), thdd = (g * s - xdd * c) / l;
    S.x = [x + v * dt, v + xdd * dt, th + om * dt, om + thdd * dt]; S.t += dt;
    if (Math.abs(S.x[2]) > Math.PI / 2) S.fell = true;
    if (Math.round(S.t / dt) % 3 === 0) { S.hist.push([S.t, S.x[0], S.x[2], u]); if (S.hist.length > 300) S.hist.shift(); }
  }
  function draw() {
    const gr = w.frame(), { ctx, W, H, c } = gr, [x, , th] = S.x;
    const v = KB.view({ x: 10, y: 10, w: W * 0.5 - 20, h: H - 20 }, [x - 4, x + 4], [-0.8, 2.6], true);
    KB.path(ctx, v, [[x - 6, 0], [x + 6, 0]], c.faint, 2);
    for (let k = Math.floor(x - 6); k < x + 6; k++) KB.path(ctx, v, [[k, 0], [k, -0.15]], c.faint, 1);
    ctx.fillStyle = c.line; ctx.fillRect(v.X(x - 0.5), v.Y(0.45), v.s, 0.4 * v.s);
    const tip = [x + l * Math.sin(th), 0.45 + l * Math.cos(th)]; KB.path(ctx, v, [[x, 0.45], tip], c.fg, 4); KB.dot(ctx, v, tip[0], tip[1], 8, c.acc);
    const t0 = S.hist.length ? S.hist[0][0] : 0, t1 = Math.max(4, S.t + P.N * Ts);
    const pv = KB.view({ x: W * 0.53, y: 20, w: W * 0.45, h: H - 50 }, [t0, t1], [-1.2, 1.2]);
    ctx.strokeStyle = c.grid; ctx.strokeRect(pv.box.x, pv.box.y, pv.box.w, pv.box.h); KB.path(ctx, pv, [[t0, 0], [t1, 0]], c.grid, 1);
    KB.path(ctx, pv, [[t0, 1], [t1, 1]], c.red, 1, [4, 4]); KB.path(ctx, pv, [[t0, -1], [t1, -1]], c.red, 1, [4, 4]);
    KB.path(ctx, pv, S.hist.map((q) => [q[0], q[2]]), c.acc, 1.8);
    KB.path(ctx, pv, S.hist.map((q) => [q[0], q[3] / w.p.umax]), c.amber, 1.2);
    if (S.pred.length) { KB.path(ctx, pv, [[S.t, S.x[2]], ...S.pred], c.green, 2, [3, 3]); KB.path(ctx, pv, [[S.t, -1.15], [S.t, 1.15]], c.faint, 1); }
    ctx.fillStyle = c.muted; ctx.fillText("θ [rad] · u / limit (red = limit) · green = MPC prediction", pv.box.x, 12);
    w.say(`${w.p.mode} · force ${S.u.toFixed(2)} N (limit ${w.p.umax} N) · angle ${((th * 180) / Math.PI).toFixed(1)}°${S.fell ? " · <b>the pole fell</b>" : ""}`);
  }
  reset();
});

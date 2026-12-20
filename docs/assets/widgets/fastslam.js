/* FastSLAM 1.0 and 2.0 (after PythonRobotics SLAM/FastSLAM1 and FastSLAM2). 2.0 samples each pose from a proposal
 * that already includes the current measurement, so fewer particles are wasted. Each particle is one guess of the robot's path and
 * carries its own small map: one 2x2 EKF per landmark. Particles whose maps explain the measurements best
 * get the highest weight and survive resampling.
 *   w ∝ N(z ; ẑ, S),   S = H Σ Hᵀ + Q   (per landmark, per particle)
 */
KB.register("fastslam", (el) => {
  const { M } = KB, dt = 0.1;
  const LM = [[10, -2], [15, 10], [3, 15], [-5, 20], [-10, 8], [-3, 2], [6, 6], [12, 22]];
  const w = KB.ui(el, {
    height: 360,
    controls: [
      { k: "algo", label: "Algorithm", options: ["FastSLAM 1.0", "FastSLAM 2.0"], value: "FastSLAM 1.0" },
      { k: "n", label: "Particles", min: 1, max: 100, step: 1, value: 30 },
      { k: "range", label: "Sensor range [m]", min: 3, max: 25, step: 0.5, value: 10 },
      { k: "odo", label: "Odometry noise (yaw rate σ) [deg/s]", min: 1, max: 30, step: 1, value: 8 },
      { k: "reset", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  const RN = 0.2, BN = 2 * Math.PI / 180, Q = [[RN ** 2, 0], [0, BN ** 2]];
  let S, anim;
  function reset() {
    const ps = []; for (let i = 0; i < w.p.n; i++) ps.push({ x: [0, 0, 0], w: 1 / w.p.n, lm: {}, h: [] });
    S = { r: KB.rng(17), k: 0, xt: [0, 0, 0], xd: [0, 0, 0], ps, ht: [], hd: [], seen: [], res: 0 };
    if (!anim || !anim.running) anim = KB.loop(w, () => { step(); draw(); return S.k < 900; });
  }
  const mv = (x, v, om) => [x[0] + v * Math.cos(x[2]) * dt, x[1] + v * Math.sin(x[2]) * dt, KB.wrap(x[2] + om * dt)];
  function step() {
    const { r } = S, v = 1.2, om = 0.1, os = w.p.odo * Math.PI / 180;
    S.xt = mv(S.xt, v, om);
    const vd = v + 0.1 * r.normal(), od = om + os * r.normal();
    S.xd = mv(S.xd, vd, od);
    const zs = [];
    LM.forEach((l, id) => { const dx = l[0] - S.xt[0], dy = l[1] - S.xt[1], d = Math.hypot(dx, dy);
      if (d <= w.p.range) zs.push([id, d + RN * r.normal(), KB.wrap(Math.atan2(dy, dx) - S.xt[2] + BN * r.normal())]); });
    S.seen = zs.map((z) => z[0]);
    S.ps.forEach((p) => {
      let lw = Math.log(p.w + 1e-300), fs2 = w.p.algo === "FastSLAM 2.0";
      if (!fs2) p.x = mv(p.x, vd + 0.1 * r.normal(), od + os * r.normal());
      else {
        // FastSLAM 2.0: start from the predicted mean, then fold in every re-observed landmark before sampling
        let mu = mv(p.x, vd, od), P = [[(0.1 * dt) ** 2 + 1e-4, 0, 0], [0, (0.1 * dt) ** 2 + 1e-4, 0], [0, 0, (os * dt) ** 2 + 1e-6]];
        zs.forEach(([id, d, b]) => {
          const L = p.lm[id]; if (!L) return;
          const ex = L.mu[0] - mu[0], ey = L.mu[1] - mu[1], q = ex * ex + ey * ey, sq = Math.sqrt(q);
          const Hm = [[ex / sq, ey / sq], [-ey / q, ex / q]], Hx = [[-ex / sq, -ey / sq, 0], [ey / q, -ex / q, -1]];
          const Qj = M.add(M.mul(M.mul(Hm, L.S), M.T(Hm)), Q), Sz = M.add(M.mul(M.mul(Hx, P), M.T(Hx)), Qj), Si = M.inv(Sz);
          const y = [d - sq, KB.wrap(b - (Math.atan2(ey, ex) - mu[2]))];
          const md = y[0] * (Si[0][0] * y[0] + Si[0][1] * y[1]) + y[1] * (Si[1][0] * y[0] + Si[1][1] * y[1]);
          lw += -0.5 * md - 0.5 * Math.log(Sz[0][0] * Sz[1][1] - Sz[0][1] * Sz[1][0]);   // weight uses the proposal's own spread
          const K = M.mul(M.mul(P, M.T(Hx)), Si);
          mu = mu.map((v, i) => v + K[i][0] * y[0] + K[i][1] * y[1]); P = M.mul(M.sub(M.eye(3), M.mul(K, Hx)), P);
        });
        const Lc = M.chol(P), n3 = [r.normal(), r.normal(), r.normal()];
        p.x = mu.map((v, i) => v + Lc[i][0] * n3[0] + Lc[i][1] * n3[1] + Lc[i][2] * n3[2]); p.x[2] = KB.wrap(p.x[2]);
      }
      zs.forEach(([id, d, b]) => {
        const L = p.lm[id];
        if (!L) {   // first sighting: invert the measurement and its Jacobian
          const a = p.x[2] + b, mu = [p.x[0] + d * Math.cos(a), p.x[1] + d * Math.sin(a)];
          const Gz = [[Math.cos(a), -d * Math.sin(a)], [Math.sin(a), d * Math.cos(a)]];
          p.lm[id] = { mu, S: M.mul(M.mul(Gz, Q), M.T(Gz)) }; return;
        }
        const ex = L.mu[0] - p.x[0], ey = L.mu[1] - p.x[1], q = ex * ex + ey * ey, sq = Math.sqrt(q);
        const H = [[ex / sq, ey / sq], [-ey / q, ex / q]];
        const Sm = M.add(M.mul(M.mul(H, L.S), M.T(H)), Q), Si = M.inv(Sm);
        const y = [d - sq, KB.wrap(b - (Math.atan2(ey, ex) - p.x[2]))];
        const K = M.mul(M.mul(L.S, M.T(H)), Si);
        L.mu = [L.mu[0] + K[0][0] * y[0] + K[0][1] * y[1], L.mu[1] + K[1][0] * y[0] + K[1][1] * y[1]];
        L.S = M.mul(M.sub(M.eye(2), M.mul(K, H)), L.S);
        const md = y[0] * (Si[0][0] * y[0] + Si[0][1] * y[1]) + y[1] * (Si[1][0] * y[0] + Si[1][1] * y[1]);
        const det = Sm[0][0] * Sm[1][1] - Sm[0][1] * Sm[1][0];
        if (!fs2) lw += -0.5 * md - 0.5 * Math.log(det);
      });
      p.lw = lw; p.h.push([p.x[0], p.x[1]]); if (p.h.length > 400) p.h.shift();
    });
    const mx = Math.max(...S.ps.map((p) => p.lw)); let sum = 0;
    S.ps.forEach((p) => { p.w = Math.exp(p.lw - mx); sum += p.w; }); S.ps.forEach((p) => (p.w /= sum));
    const neff = 1 / S.ps.reduce((a, p) => a + p.w * p.w, 0);
    if (neff < S.ps.length / 2) {
      const n = S.ps.length, out = [], u0 = r() / n; let cum = S.ps[0].w, j = 0;
      for (let i = 0; i < n; i++) { const u = u0 + i / n; while (u > cum && j < n - 1) cum += S.ps[++j].w; out.push(clone(S.ps[j])); }
      out.forEach((p) => (p.w = 1 / n)); S.ps = out; S.res++;
    }
    S.ht.push(S.xt.slice(0, 2)); S.hd.push(S.xd.slice(0, 2)); S.k++;
  }
  const clone = (p) => ({ x: p.x.slice(), w: p.w, h: p.h.slice(), lm: Object.fromEntries(Object.entries(p.lm).map(([k, L]) => [k, { mu: L.mu.slice(), S: L.S.map((r) => r.slice()) }])) });
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-16, 20], [-6, 26], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    LM.forEach((l, id) => { if (S.seen.includes(id)) KB.path(ctx, v, [S.xt.slice(0, 2), l], c.grid, 1);
      ctx.fillStyle = c.fg; ctx.fillRect(v.X(l[0]) - 3.5, v.Y(l[1]) - 3.5, 7, 7); });
    const best = S.ps.reduce((a, p) => (p.w > a.w ? p : a), S.ps[0]);
    ctx.globalAlpha = 0.25; S.ps.forEach((p) => KB.path(ctx, v, p.h, c.acc, 1)); ctx.globalAlpha = 1;
    S.ps.forEach((p) => KB.dot(ctx, v, p.x[0], p.x[1], 2, c.acc));
    Object.values(best.lm).forEach((L) => { KB.ellipse(ctx, v, L.mu[0], L.mu[1], L.S, c.green, 2, 0.12); KB.dot(ctx, v, L.mu[0], L.mu[1], 2.5, c.green); });
    KB.path(ctx, v, S.ht, c.fg, 1.5, [5, 4]);
    KB.path(ctx, v, S.hd, c.amber, 1.5);
    KB.path(ctx, v, best.h, c.line, 2.2);
    KB.pose(ctx, v, best.x[0], best.x[1], best.x[2], c.line, 10);
    const err = Math.hypot(best.x[0] - S.xt[0], best.x[1] - S.xt[1]);
    w.say(`<span style="color:${c.acc}">●</span> particles and their path histories &nbsp; <span style="color:${c.green}">◯</span> best particle's map &nbsp; ` +
      `<span style="color:${c.line}">━</span> best particle's path &nbsp; <span style="color:${c.amber}">━</span> odometry only<br>` +
      `t = ${(S.k * dt).toFixed(1)} s · best particle error ${err.toFixed(2)} m · resampled ${S.res}×`);
  }
  reset();
});

/* Particle filter localization (after PythonRobotics Localization/particle_filter).
 * Each particle is a guess [x, y, yaw]. Move every particle with noisy odometry, weight it by how well it
 * explains the measured ranges to known landmarks, then resample when the weights collapse.
 *   w_i ∝ Π_j N(z_j ; ‖landmark_j − p_i‖, σ²)
 */
KB.register("particle-filter", (el) => {
  const dt = 0.1, LM = [[10, 0], [10, 10], [0, 15], [-5, 20], [-8, 5]];
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "n", label: "Number of particles", min: 10, max: 1000, step: 10, value: 200 },
      { k: "zs", label: "Range noise σ [m]", min: 0.05, max: 3, step: 0.05, value: 0.4 },
      { k: "maxr", label: "Sensor range [m]", min: 5, max: 30, step: 1, value: 20 },
      { k: "lost", check: true, label: "Start lost (spread particles everywhere)", value: false },
      { k: "reset", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  let S, anim;
  function reset() {
    const r = KB.rng(21), n = w.p.n;
    const ps = [];
    for (let i = 0; i < n; i++) ps.push(w.p.lost ? [-12 + 24 * r(), -2 + 24 * r(), 2 * Math.PI * r()] : [0.3 * r.normal(), 0.3 * r.normal(), 0.05 * r.normal()]);
    S = { r, k: 0, xt: [0, 0, 0], xd: [0, 0, 0], ps, wt: new Array(n).fill(1 / n), ht: [], hd: [], he: [], neff: n, res: 0 };
    if (!anim || !anim.running) anim = KB.loop(w, () => { step(); draw(); return S.k < 700; });
  }
  const mv = (x, v, om) => [x[0] + v * Math.cos(x[2]) * dt, x[1] + v * Math.sin(x[2]) * dt, x[2] + om * dt];
  function step() {
    const { r } = S, v = 1, om = 0.1;
    S.xt = mv(S.xt, v, om);
    const vd = v + 0.2 * r.normal(), omd = om + 0.15 * r.normal();
    S.xd = mv(S.xd, vd, omd);
    const z = LM.map((l) => { const d = Math.hypot(l[0] - S.xt[0], l[1] - S.xt[1]); return d <= w.p.maxr ? d + w.p.zs * r.normal() : null; });
    const sig = w.p.zs;
    S.ps = S.ps.map((p, i) => {
      const q = mv(p, vd + 0.2 * r.normal(), omd + 0.15 * r.normal());
      let lw = 0;
      z.forEach((zz, j) => { if (zz === null) return; const d = Math.hypot(LM[j][0] - q[0], LM[j][1] - q[1]); lw += -0.5 * ((d - zz) / sig) ** 2; });
      S.wt[i] = Math.log(S.wt[i] + 1e-300) + lw; return q;
    });
    const mx = Math.max(...S.wt); let sum = 0;
    S.wt = S.wt.map((a) => { const e = Math.exp(a - mx); sum += e; return e; }).map((a) => a / sum);
    S.neff = 1 / S.wt.reduce((a, b) => a + b * b, 0);
    if (S.neff < S.ps.length / 2) {   // low-variance resampling
      const n = S.ps.length, out = [], step0 = r() / n; let cum = S.wt[0], j = 0;
      for (let i = 0; i < n; i++) { const u = step0 + i / n; while (u > cum && j < n - 1) cum += S.wt[++j]; out.push(S.ps[j].slice()); }
      S.ps = out; S.wt = new Array(n).fill(1 / n); S.res++;
    }
    let ex = 0, ey = 0, ec = 0, es = 0;
    S.ps.forEach((p, i) => { ex += S.wt[i] * p[0]; ey += S.wt[i] * p[1]; ec += S.wt[i] * Math.cos(p[2]); es += S.wt[i] * Math.sin(p[2]); });
    S.xe = [ex, ey, Math.atan2(es, ec)]; S.z = z;
    S.ht.push(S.xt.slice(0, 2)); S.hd.push(S.xd.slice(0, 2)); S.he.push([ex, ey]); S.k++;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-13, 13], [-3, 23], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    LM.forEach((l, j) => {
      if (S.z && S.z[j] !== null) KB.path(ctx, v, [S.xt.slice(0, 2), l], c.grid, 1);
      ctx.fillStyle = c.fg; ctx.fillRect(v.X(l[0]) - 4, v.Y(l[1]) - 4, 8, 8);
    });
    const wmax = Math.max(...S.wt);
    S.ps.forEach((p, i) => { ctx.globalAlpha = 0.25 + 0.75 * (S.wt[i] / wmax); KB.dot(ctx, v, p[0], p[1], 1.8, c.acc); });
    ctx.globalAlpha = 1;
    KB.path(ctx, v, S.ht, c.fg, 1.5, [5, 4]);
    KB.path(ctx, v, S.hd, c.amber, 1.5);
    KB.path(ctx, v, S.he, c.line, 2.2);
    if (S.xe) KB.pose(ctx, v, S.xe[0], S.xe[1], S.xe[2], c.line, 10);
    const err = S.xe ? Math.hypot(S.xe[0] - S.xt[0], S.xe[1] - S.xt[1]) : 0;
    w.say(`■ landmarks &nbsp; <span style="color:${c.acc}">●</span> particles (darker = heavier) &nbsp; <b>- -</b> truth &nbsp; ` +
      `<span style="color:${c.amber}">━</span> dead reckoning &nbsp; <span style="color:${c.line}">━</span> PF estimate<br>` +
      `t = ${(S.k * dt).toFixed(1)} s · error ${err.toFixed(2)} m · effective particles ${S.neff.toFixed(0)} / ${S.ps.length} · resampled ${S.res}×`);
  }
  reset();
});

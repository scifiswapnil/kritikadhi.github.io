/* How EKF, UKF, CKF and EnKF push a Gaussian through a nonlinear function.
 * Input:  polar (range r, bearing θ) ~ N(μ, Σ).   Function: x = r cos θ, y = r sin θ.
 * EKF: linearise with the Jacobian. UKF: 2n+1 weighted sigma points. CKF: 2n equally weighted cubature
 * points. EnKF: an ensemble of random samples. Grey dots are the true (Monte Carlo) answer.
 */
KB.register("sigma-points", (el) => {
  const { M } = KB;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "r", label: "Mean range r [m]", min: 2, max: 10, step: 0.1, value: 6 },
      { k: "sr", label: "Range noise σr [m]", min: 0.05, max: 2, step: 0.05, value: 0.4 },
      { k: "sb", label: "Bearing noise σθ [deg]", min: 1, max: 60, step: 1, value: 30 },
      { k: "ens", label: "EnKF ensemble size", min: 5, max: 200, step: 1, value: 20 },
      { k: "show", label: "Show", options: ["all", "EKF", "UKF", "CKF", "EnKF"], value: "all" },
    ],
  }, draw);
  const f = (p) => [p[0] * Math.cos(p[1]), p[0] * Math.sin(p[1])];
  const stats = (pts, wm, wc) => {
    const n = pts.length; wm = wm || pts.map(() => 1 / n); wc = wc || wm;
    const mu = [0, 0]; pts.forEach((q, i) => { mu[0] += wm[i] * q[0]; mu[1] += wm[i] * q[1]; });
    const P = [[0, 0], [0, 0]];
    pts.forEach((q, i) => { const d = [q[0] - mu[0], q[1] - mu[1]]; P[0][0] += wc[i] * d[0] * d[0]; P[0][1] += wc[i] * d[0] * d[1]; P[1][1] += wc[i] * d[1] * d[1]; });
    P[1][0] = P[0][1]; return { mu, P };
  };
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const mu = [w.p.r, Math.PI / 2], Sig = [[w.p.sr ** 2, 0], [0, (w.p.sb * Math.PI / 180) ** 2]];
    const v = KB.axes(g, [-11, 11], [-2, 12], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    const r = KB.rng(11);
    const mc = []; for (let i = 0; i < 3000; i++) mc.push(f([mu[0] + w.p.sr * r.normal(), mu[1] + Sig[1][1] ** 0.5 * r.normal()]));
    ctx.globalAlpha = 0.35; mc.forEach((q) => KB.dot(ctx, v, q[0], q[1], 1.2, c.faint)); ctx.globalAlpha = 1;
    const truth = stats(mc);
    KB.ellipse(ctx, v, truth.mu[0], truth.mu[1], truth.P, c.fg, 2);
    KB.dot(ctx, v, truth.mu[0], truth.mu[1], 3, c.fg);
    const res = {};
    // EKF
    const J = [[Math.cos(mu[1]), -mu[0] * Math.sin(mu[1])], [Math.sin(mu[1]), mu[0] * Math.cos(mu[1])]];
    res.EKF = { mu: f(mu), P: M.mul(M.mul(J, Sig), M.T(J)), col: c.amber, pts: [] };
    // UKF (alpha=1, beta=2, kappa=1 for n=2, so lambda = 1)
    const n = 2, lam = 1, Lu = M.chol(M.scale(Sig, n + lam));
    const sp = [mu.slice()]; for (let i = 0; i < n; i++) { sp.push([mu[0] + Lu[0][i], mu[1] + Lu[1][i]]); sp.push([mu[0] - Lu[0][i], mu[1] - Lu[1][i]]); }
    const wm = [lam / (n + lam), ...new Array(2 * n).fill(1 / (2 * (n + lam)))];
    const wc = wm.slice(); wc[0] += 2;   // beta = 2 (alpha = 1)
    const ups = sp.map(f); res.UKF = { ...stats(ups, wm, wc), col: c.line, pts: ups };
    // CKF: 2n points at ±sqrt(n) along the Cholesky columns, equal weights
    const Lc = M.chol(M.scale(Sig, n)), cp = [];
    for (let i = 0; i < n; i++) { cp.push([mu[0] + Lc[0][i], mu[1] + Lc[1][i]]); cp.push([mu[0] - Lc[0][i], mu[1] - Lc[1][i]]); }
    const cps = cp.map(f); res.CKF = { ...stats(cps), col: c.green, pts: cps };
    // EnKF: random ensemble
    const r2 = KB.rng(5), en = [];
    for (let i = 0; i < w.p.ens; i++) en.push(f([mu[0] + w.p.sr * r2.normal(), mu[1] + Sig[1][1] ** 0.5 * r2.normal()]));
    res.EnKF = { ...stats(en), col: c.pink, pts: en };
    const err = (e) => Math.hypot(e.mu[0] - truth.mu[0], e.mu[1] - truth.mu[1]);
    let txt = `<b>grey</b> true spread (3000 samples) and its 2σ ellipse in black<br>`;
    Object.entries(res).forEach(([name, e]) => {
      if (w.p.show !== "all" && w.p.show !== name) return;
      KB.ellipse(ctx, v, e.mu[0], e.mu[1], e.P, e.col, 2);
      KB.dot(ctx, v, e.mu[0], e.mu[1], 3.5, e.col);
      e.pts.forEach((q) => KB.dot(ctx, v, q[0], q[1], 4, e.col, true));
      txt += `<span style="color:${e.col}">━ ${name}</span> mean off by ${err(e).toFixed(2)} m &nbsp; `;
    });
    w.say(txt);
  }
});

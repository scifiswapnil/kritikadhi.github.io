/* A 2-D Gaussian: mean, covariance, correlation, and the ellipse that summarises them.
 *   Σ = [[σx², ρσxσy], [ρσxσy, σy²]]
 * Samples are drawn as  x = μ + L n  with L the Cholesky factor of Σ and n ~ N(0, I).
 * "Push through a rotation" shows Σ' = R Σ Rᵀ, the rule a Kalman filter uses to predict.
 */
KB.register("covariance-2d", (el) => {
  const w = KB.ui(el, {
    height: 320,
    caption: "Each dot is one possible robot position. The inner and outer ellipses hold about 39% and 86% of the dots (1σ and 2σ in 2-D).",
    controls: [
      { k: "sx", label: "σx [m]", min: 0.1, max: 2, step: 0.05, value: 1.2 },
      { k: "sy", label: "σy [m]", min: 0.1, max: 2, step: 0.05, value: 0.5 },
      { k: "rho", label: "correlation ρ", min: -0.95, max: 0.95, step: 0.05, value: 0.6 },
      { k: "rot", label: "then rotate by [deg]", min: -90, max: 90, step: 1, value: 0 },
      { k: "n", label: "samples", min: 50, max: 2000, step: 50, value: 600 },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const { sx, sy, rho, rot, n } = w.p, M = KB.M;
    let S = [[sx * sx, rho * sx * sy], [rho * sx * sy, sy * sy]];
    const a = (rot * Math.PI) / 180, R = [[Math.cos(a), -Math.sin(a)], [Math.sin(a), Math.cos(a)]];
    S = M.mul(M.mul(R, S), M.T(R));
    const L = M.chol(S), r = KB.rng(11);
    const v = KB.axes(g, [-4, 4], [-3, 3], { equal: true, xlabel: "x", ylabel: "y" });
    let in1 = 0; const Si = M.inv(S);
    ctx.globalAlpha = 0.5;
    for (let i = 0; i < n; i++) {
      const e = [r.normal(), r.normal()], x = L[0][0] * e[0], y = L[1][0] * e[0] + L[1][1] * e[1];
      const d2 = x * (Si[0][0] * x + Si[0][1] * y) + y * (Si[1][0] * x + Si[1][1] * y); if (d2 <= 1) in1++;
      KB.dot(ctx, v, x, y, 1.8, c.line);
    }
    ctx.globalAlpha = 1;
    KB.ellipse(ctx, v, 0, 0, S, c.acc, 1); KB.ellipse(ctx, v, 0, 0, S, c.acc, 2);
    const tr = (S[0][0] + S[1][1]) / 2, q = Math.sqrt(((S[0][0] - S[1][1]) / 2) ** 2 + S[0][1] ** 2);
    w.say(`Σ = [[${S[0][0].toFixed(2)}, ${S[0][1].toFixed(2)}], [${S[1][0].toFixed(2)}, ${S[1][1].toFixed(2)}]] · eigenvalues (variances along the ellipse axes) ${(tr + q).toFixed(2)}, ${(tr - q).toFixed(2)} · ` +
      `inside 1σ: ${((100 * in1) / n).toFixed(0)}% (theory 39%) · det Σ = ${(S[0][0] * S[1][1] - S[0][1] ** 2).toFixed(3)} (area of uncertainty; rotation does not change it)`);
  }
});

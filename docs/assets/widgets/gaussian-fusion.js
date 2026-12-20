/* Bayes' rule with Gaussians: multiply a prior belief by a measurement likelihood.
 *   posterior ∝ N(x; μ0, σ0²) · N(z; x, σz²)
 *   σ² = (1/σ0² + 1/σz²)⁻¹,   μ = σ² (μ0/σ0² + z/σz²)  =  μ0 + K (z − μ0),  K = σ0² / (σ0² + σz²)
 * This one multiplication is the update step of a 1-D Kalman filter.
 */
KB.register("gaussian-fusion", (el) => {
  const w = KB.ui(el, {
    height: 280,
    caption: "Blue: what the robot believed (prior). Amber: what the sensor says (likelihood). Purple: the combined belief (posterior).",
    controls: [
      { k: "m0", label: "prior mean μ₀ [m]", min: 0, max: 10, step: 0.1, value: 4 },
      { k: "s0", label: "prior σ₀ [m]", min: 0.2, max: 3, step: 0.05, value: 1.5 },
      { k: "z", label: "measurement z [m]", min: 0, max: 10, step: 0.1, value: 6 },
      { k: "sz", label: "sensor σ_z [m]", min: 0.2, max: 3, step: 0.05, value: 0.8 },
      { k: "hist", check: true, label: "Samples from posterior", value: false },
    ],
  }, draw);
  const pdf = (x, m, s) => Math.exp(-0.5 * ((x - m) / s) ** 2) / (s * Math.sqrt(2 * Math.PI));
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const { m0, s0, z, sz } = w.p;
    const v2 = 1 / (1 / (s0 * s0) + 1 / (sz * sz)), s = Math.sqrt(v2), K = s0 * s0 / (s0 * s0 + sz * sz), m = m0 + K * (z - m0);
    const top = Math.max(pdf(m, m, s), pdf(m0, m0, s0), pdf(z, z, sz)) * 1.15;
    const v = KB.axes(g, [0, 10], [0, top], { xlabel: "position x [m]", ylabel: "probability density" });
    const curve = (mu, sg) => { const pts = []; for (let i = 0; i <= 300; i++) { const x = (10 * i) / 300; pts.push([x, pdf(x, mu, sg)]); } return pts; };
    if (w.p.hist) {
      const r = KB.rng(7), bins = new Array(50).fill(0), N = 2000;
      for (let i = 0; i < N; i++) { const x = m + s * r.normal(); const b = Math.floor(x / 0.2); if (b >= 0 && b < 50) bins[b]++; }
      ctx.globalAlpha = 0.25; ctx.fillStyle = c.acc;
      bins.forEach((n, b) => { const hgt = n / N / 0.2; ctx.fillRect(v.X(b * 0.2), v.Y(hgt), v.X(0.2) - v.X(0) - 1, v.Y(0) - v.Y(hgt)); });
      ctx.globalAlpha = 1;
    }
    KB.path(ctx, v, curve(m0, s0), c.line, 2);
    KB.path(ctx, v, curve(z, sz), c.amber, 2);
    KB.path(ctx, v, curve(m, s), c.acc, 3);
    [[m0, c.line], [z, c.amber], [m, c.acc]].forEach(([x, col]) => KB.path(ctx, v, [[x, 0], [x, top * 0.04]], col, 3));
    w.say(`Kalman gain K = σ₀² / (σ₀² + σ_z²) = <b>${K.toFixed(2)}</b> · posterior μ = μ₀ + K(z − μ₀) = <b>${m.toFixed(2)} m</b> · posterior σ = <b>${s.toFixed(2)} m</b> (always smaller than both ${s0.toFixed(2)} and ${sz.toFixed(2)}: two clues beat one)`);
  }
});

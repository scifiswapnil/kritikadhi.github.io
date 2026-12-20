/* Uncertainty of a pose on SE(2): the "banana".
 * A robot drives straight in small steps with a little heading noise per step. Monte-Carlo samples
 * of the end pose form a curved cloud. Two Gaussian models are fitted to the same samples:
 *   - flat:  N(μ, Σ) over the raw numbers (x, y, θ)            -> an ellipse in x-y
 *   - Lie:   T = T̄ · exp(ξ),  ξ ~ N(0, Σξ) in the tangent space -> a curved region
 * and each model's 95 % region is drawn. The readout counts how many real samples fall inside.
 */
KB.register("se2-banana", (el) => {
  const w = KB.ui(el, {
    height: 380,
    controls: [
      { k: "sth", label: "Heading noise per step σθ [deg]", min: 0.5, max: 12, step: 0.1, value: 8 },
      { k: "n", label: "Steps (0.25 m each)", min: 4, max: 40, step: 1, value: 16 },
      { k: "sd", label: "Along-track noise per step [cm]", min: 0, max: 5, step: 0.1, value: 0.5 },
      { k: "show", label: "Show", options: ["Both models", "Flat Gaussian only", "Lie-group Gaussian only"], value: "Both models" },
    ],
  }, draw);

  const wrap = KB.wrap;
  // SE(2) exp / log with closed forms (ξ = [ρx, ρy, θ]).
  function V(th) {
    if (Math.abs(th) < 1e-6) return [[1, -th / 2], [th / 2, 1]];
    const s = Math.sin(th) / th, c = (1 - Math.cos(th)) / th;
    return [[s, -c], [c, s]];
  }
  function exp(xi) { const M = V(xi[2]); return [M[0][0] * xi[0] + M[0][1] * xi[1], M[1][0] * xi[0] + M[1][1] * xi[1], xi[2]]; }
  function log(T) {
    const th = wrap(T[2]), M = V(th), det = M[0][0] * M[1][1] - M[0][1] * M[1][0];
    return [(M[1][1] * T[0] - M[0][1] * T[1]) / det, (-M[1][0] * T[0] + M[0][0] * T[1]) / det, th];
  }
  const compose = (a, b) => { const c = Math.cos(a[2]), s = Math.sin(a[2]); return [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2])]; };
  const inverse = (a) => { const c = Math.cos(a[2]), s = Math.sin(a[2]); return [-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]]; };

  function cov3(vs, mean) {
    const C = KB.M.zeros(3, 3);
    vs.forEach((v) => { for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) C[i][j] += (v[i] - mean[i]) * (v[j] - mean[j]); });
    return C.map((r) => r.map((x) => x / (vs.length - 1)));
  }

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const N = 700, r = KB.rng(11), steps = w.p.n, d = 0.25, sth = w.p.sth * Math.PI / 180, sd = w.p.sd / 100;
    const S = [];
    for (let k = 0; k < N; k++) {
      let T = [0, 0, 0];
      for (let i = 0; i < steps; i++) T = compose(T, [d + sd * r.normal(), 0, sth * r.normal()]);
      S.push(T);
    }
    // Flat model.
    const mu = [0, 1, 2].map((i) => S.reduce((a, s) => a + s[i], 0) / N);
    const Cf = cov3(S, mu), Cxy = [[Cf[0][0], Cf[0][1]], [Cf[1][0], Cf[1][1]]];
    const iCxy = KB.M.inv(Cxy);
    const chi2_2 = 5.991; // 95 % for 2 dof
    // Lie model: iterate the mean on the group, then fit Σξ in the tangent space.
    let Tm = [steps * d, 0, 0];
    for (let it = 0; it < 6; it++) {
      const m = [0, 0, 0]; S.forEach((s) => { const xi = log(compose(inverse(Tm), s)); for (let i = 0; i < 3; i++) m[i] += xi[i] / N; });
      Tm = compose(Tm, exp(m));
    }
    const XI = S.map((s) => log(compose(inverse(Tm), s)));
    const Cl = cov3(XI, [0, 0, 0]), iCl = KB.M.inv(Cl);
    // Marginal density of the Lie model on an x-y grid (integrate over θ), then its 95 % level.
    const L = steps * d, ys = S.map((q) => Math.abs(q[1])).sort((a, b) => a - b), spread = Math.max(0.6, 1.15 * ys[Math.floor(0.995 * N)]), xr = [Math.min(-0.3, Math.min(...S.map((q) => q[0])) - 0.3), L + 0.6], yr = [-spread, spread];
    const v = KB.axes(g, xr, yr, { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    const GX = 110, GY = Math.round(GX * (yr[1] - yr[0]) / (xr[1] - xr[0])) || 40, NT = 31;
    const sT = Math.sqrt(Cl[2][2]), dens = new Float64Array(GX * GY);
    const cell = (gx, gy) => [xr[0] + (gx + 0.5) * (xr[1] - xr[0]) / GX, yr[0] + (gy + 0.5) * (yr[1] - yr[0]) / GY];
    const iTm = inverse(Tm);
    const pdf = (x, y) => {
      let sum = 0;
      for (let t = 0; t < NT; t++) {
        const th = Tm[2] + (t / (NT - 1) - 0.5) * 8 * sT;
        const xi = log(compose(iTm, [x, y, th]));
        let q = 0; for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) q += xi[i] * iCl[i][j] * xi[j];
        sum += Math.exp(-0.5 * q);
      }
      return sum;
    };
    for (let gy = 0; gy < GY; gy++) for (let gx = 0; gx < GX; gx++) { const [x, y] = cell(gx, gy); dens[gy * GX + gx] = pdf(x, y); }
    const sorted = Array.from(dens).sort((a, b) => b - a), tot = sorted.reduce((a, b) => a + b, 0);
    let acc = 0, level = 0; for (const s of sorted) { acc += s; if (acc >= 0.95 * tot) { level = s; break; } }
    const show = w.p.show, showFlat = show !== "Lie-group Gaussian only", showLie = show !== "Flat Gaussian only";
    let lieArea = 0;
    const cw = (xr[1] - xr[0]) / GX, ch = (yr[1] - yr[0]) / GY;
    for (let gy = 0; gy < GY; gy++) for (let gx = 0; gx < GX; gx++) if (dens[gy * GX + gx] >= level) {
      lieArea += cw * ch;
      if (showLie) { const [x, y] = cell(gx, gy); ctx.fillStyle = c.acc; ctx.globalAlpha = 0.22; ctx.fillRect(v.X(x - cw / 2), v.Y(y + ch / 2), cw * v.s + 0.6, ch * v.s + 0.6); ctx.globalAlpha = 1; }
    }
    // Samples.
    S.forEach((s) => KB.dot(ctx, v, s[0], s[1], 1.4, c.muted));
    if (showFlat) {
      KB.ellipse(ctx, v, mu[0], mu[1], Cxy, c.amber, Math.sqrt(chi2_2));
      KB.dot(ctx, v, mu[0], mu[1], 4, c.amber);
    }
    KB.pose(ctx, v, 0, 0, 0, c.fg, 10);
    if (showLie) KB.pose(ctx, v, Tm[0], Tm[1], Tm[2], c.acc, 10);
    // Coverage of the real samples.
    let inFlat = 0, inLie = 0;
    S.forEach((s) => {
      const dx = s[0] - mu[0], dy = s[1] - mu[1];
      if (dx * (iCxy[0][0] * dx + iCxy[0][1] * dy) + dy * (iCxy[1][0] * dx + iCxy[1][1] * dy) <= chi2_2) inFlat++;
      const gx = Math.floor((s[0] - xr[0]) / cw), gy = Math.floor((s[1] - yr[0]) / ch);
      if (gx >= 0 && gy >= 0 && gx < GX && gy < GY && dens[gy * GX + gx] >= level) inLie++;
    });
    const det = Cxy[0][0] * Cxy[1][1] - Cxy[0][1] ** 2, flatArea = Math.PI * chi2_2 * Math.sqrt(Math.max(det, 0));
    w.say(`<span style="color:${c.muted}">•</span> ${N} simulated end poses &nbsp; ` +
      `<span style="color:${c.amber}">◯</span> flat Gaussian on (x, y, θ), 95 % &nbsp; <span style="color:${c.acc}">■</span> Gaussian in the Lie algebra, 95 %<br>` +
      `Flat: holds ${(100 * inFlat / N).toFixed(0)} % of samples, area ${flatArea.toFixed(2)} m², and its centre sits where no sample is. ` +
      `Lie: holds ${(100 * inLie / N).toFixed(0)} %, area ${lieArea.toFixed(2)} m². Heading σ at the end ≈ ${(Math.sqrt(Cl[2][2]) * 180 / Math.PI).toFixed(1)}°`);
  }
});

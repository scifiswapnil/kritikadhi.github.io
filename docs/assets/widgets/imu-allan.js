/* Gyro noise as an IMU datasheet describes it.
 * Left:  Allan deviation  σ(τ)² = N²/τ + (2 ln2/π) B² + K² τ / 3   (units: °/h, τ in hours)
 * Right: heading error from integrating a still gyro for 10 minutes (white noise + rate random walk + residual bias).
 * Usage: <div class="kb-widget" data-widget="imu-allan"></div>
 */
KB.register("imu-allan", (el) => {
  const w = KB.ui(el, {
    height: 320,
    controls: [
      { k: "N", label: "Angle random walk N [°/√h]", min: 0.01, max: 2, step: 0.01, value: 0.3 },
      { k: "B", label: "Bias instability B [°/h]", min: 0.1, max: 50, step: 0.1, value: 5 },
      { k: "K", label: "Rate random walk K [°/h/√h]", min: 0, max: 50, step: 0.5, value: 5 },
      { k: "b0", label: "Uncorrected bias [°/h]", min: 0, max: 100, step: 1, value: 0 },
      { k: "seed", button: "New noise" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 5;
  const LN = Math.log10;

  function allan(tauS) {
    const t = tauS / 3600, { N, B, K } = w.p;
    return Math.sqrt(N * N / t + (2 * Math.log(2) / Math.PI) * B * B + K * K * t / 3);
  }

  function simulate(r) {
    const fs = 20, dt = 1 / fs, T = 600, n = T * fs;
    const sw = (w.p.N / 60) * Math.sqrt(fs);            // °/s per sample (white rate noise)
    const sk = (w.p.K / 3600 / 60) * Math.sqrt(dt);     // °/s step of the drifting bias
    let th = 0, b = w.p.b0 / 3600;
    const out = [[0, 0]];
    for (let i = 1; i <= n; i++) {
      b += sk * r.normal();
      th += (b + sw * r.normal()) * dt;
      if (i % 10 === 0) out.push([i * dt, th]);
    }
    return out;
  }

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const half = Math.floor(W * 0.5);
    // ---- left: Allan deviation, log-log
    const xr = [-2, 4.5];
    const curve = [];
    for (let e = xr[0]; e <= xr[1] + 1e-9; e += 0.05) curve.push([e, LN(allan(10 ** e))]);
    const ys = curve.map((q) => q[1]);
    const yr = [Math.floor(Math.min(...ys) - 0.3), Math.ceil(Math.max(...ys) + 0.1)];
    const v = KB.view({ x: 46, y: 12, w: half - 58, h: H - 44 }, xr, yr);
    ctx.lineWidth = 1; ctx.strokeStyle = c.grid; ctx.fillStyle = c.muted;
    for (let e = Math.ceil(xr[0]); e <= xr[1]; e++) {
      ctx.beginPath(); ctx.moveTo(v.X(e), v.Y(yr[0])); ctx.lineTo(v.X(e), v.Y(yr[1])); ctx.stroke();
      const lab = e === 0 ? "1" : e === 1 ? "10" : `1e${e}`; ctx.fillText(lab, v.X(e) - 6, v.Y(yr[0]) + 14);
    }
    for (let e = yr[0]; e <= yr[1]; e++) {
      ctx.beginPath(); ctx.moveTo(v.X(xr[0]), v.Y(e)); ctx.lineTo(v.X(xr[1]), v.Y(e)); ctx.stroke();
      const lab = e === 0 ? "1" : e === 1 ? "10" : e === 2 ? "100" : `1e${e}`;
      ctx.fillText(lab, v.X(xr[0]) - 6 - ctx.measureText(lab).width, v.Y(e) + 4);
    }
    ctx.fillText("averaging time τ [s]", v.X(xr[1]) - 100, v.Y(yr[0]) + 28);
    ctx.fillText("Allan deviation [°/h]", v.X(xr[0]) + 4, v.Y(yr[1]) + 11);
    // individual terms
    const term = (f) => curve.map(([e]) => [e, LN(Math.max(1e-9, f(10 ** e / 3600)))]).filter((q) => q[1] >= yr[0]);
    KB.path(ctx, v, term((t) => w.p.N / Math.sqrt(t)), c.green, 1.2, [4, 4]);
    KB.path(ctx, v, term(() => Math.sqrt(2 * Math.log(2) / Math.PI) * w.p.B), c.amber, 1.2, [4, 4]);
    if (w.p.K > 0) KB.path(ctx, v, term((t) => w.p.K * Math.sqrt(t / 3)), c.pink, 1.2, [4, 4]);
    KB.path(ctx, v, curve, c.line, 2.4);
    // reading the datasheet numbers off the plot
    KB.dot(ctx, v, LN(3600), LN(w.p.N), 4, c.green, true);
    let best = curve[0]; curve.forEach((q) => { if (q[1] < best[1]) best = q; });
    KB.dot(ctx, v, best[0], best[1], 4, c.amber);
    // ---- right: integrated heading error
    const r = KB.rng(seed);
    const runs = [0, 1, 2, 3, 4].map(() => simulate(r));
    const all = runs.flat().map((q) => q[1]);
    const env = (t) => Math.sqrt((w.p.N * w.p.N) * (t / 3600) + (w.p.K * w.p.K) * (t / 3600) ** 3 / 3);
    const lim = Math.max(0.05, ...all.map(Math.abs), 2.2 * env(600) + (w.p.b0 * 600) / 3600);
    const v2 = KB.axes(g, [0, 600], [-lim, lim], { left: half + 40, xlabel: "time still [s]", ylabel: "heading error [°]", xstep: 100 });
    // ±2σ envelope from random walk terms (about the bias line)
    ctx.fillStyle = c.line; ctx.globalAlpha = 0.12; ctx.beginPath();
    for (let t = 0; t <= 600; t += 10) { const y = v2.Y((w.p.b0 * t) / 3600 + 2 * env(t)); t ? ctx.lineTo(v2.X(t), y) : ctx.moveTo(v2.X(t), y); }
    for (let t = 600; t >= 0; t -= 10) ctx.lineTo(v2.X(t), v2.Y((w.p.b0 * t) / 3600 - 2 * env(t)));
    ctx.fill(); ctx.globalAlpha = 1;
    const cols = [c.line, c.acc, c.green, c.amber, c.pink];
    runs.forEach((run, i) => KB.path(ctx, v2, run, cols[i], 1.4));
    w.say(`<span style="color:${c.green}">○</span> N read at τ = 1 h: ${w.p.N.toFixed(2)} °/√h &nbsp; ` +
      `<span style="color:${c.amber}">●</span> minimum ${(10 ** best[1]).toFixed(2)} °/h at τ ≈ ${(10 ** best[0]).toFixed(0)} s (B alone would give 0.664·B = ${(0.664 * w.p.B).toFixed(2)}) &nbsp; ` +
      `<span style="color:${c.pink}">- -</span> rate random walk rises as √τ<br>` +
      `After 10 min still: 1σ heading wander from noise ≈ ${env(600).toFixed(3)}°, plus ${((w.p.b0 * 600) / 3600).toFixed(2)}° from the uncorrected bias.`);
  }
});

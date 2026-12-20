/* A robot signal = slow motion (2 Hz) + motor vibration (adjustable) + noise, sampled at fs.
 *   Nyquist: only frequencies below fs/2 survive sampling; anything above folds back as an alias.
 *   DFT:     X_k = Σ x_n e^{−i 2π k n / N}     (bottom panel, magnitude)
 *   filters: moving average over M samples, or first-order low-pass y ← y + α (x − y), α = Δt / (τ + Δt), τ = 1/(2π f_c)
 */
KB.register("fourier-sampling", (el) => {
  const w = KB.ui(el, {
    height: 360,
    caption: "Top: the true signal (grey), the samples the sensor delivers (dots) and the filtered output (purple). Bottom: the spectrum of the samples, up to the Nyquist frequency fs/2.",
    controls: [
      { k: "fs", label: "sample rate fs [Hz]", min: 10, max: 400, step: 5, value: 200 },
      { k: "fv", label: "vibration frequency [Hz]", min: 0, max: 120, step: 1, value: 45 },
      { k: "av", label: "vibration amplitude", min: 0, max: 1, step: 0.05, value: 0.5 },
      { k: "noise", label: "white noise σ", min: 0, max: 0.5, step: 0.01, value: 0.1 },
      { k: "filt", label: "Filter", options: ["none", "moving average", "first-order low-pass"], value: "first-order low-pass" },
      { k: "fc", label: "cutoff f_c [Hz] / window", min: 1, max: 50, step: 1, value: 8 },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const { fs, fv, av, noise, filt, fc } = w.p, T = 1, dt = 1 / fs, N = Math.round(T * fs);
    const truth = (t) => Math.sin(2 * Math.PI * 2 * t) + av * Math.sin(2 * Math.PI * fv * t);
    const r = KB.rng(5), xs = [], ts = [];
    for (let n = 0; n < N; n++) { ts.push(n * dt); xs.push(truth(n * dt) + noise * r.normal()); }
    let ys = xs.slice();
    if (filt === "moving average") { const M = Math.max(1, Math.round(fs / (2 * fc))); ys = xs.map((_, i) => { let s = 0, k = 0; for (let j = Math.max(0, i - M + 1); j <= i; j++) { s += xs[j]; k++; } return s / k; }); }
    if (filt === "first-order low-pass") { const tau = 1 / (2 * Math.PI * fc), a = dt / (tau + dt); let y = xs[0]; ys = xs.map((x) => (y += a * (x - y))); }
    const top = { ...g, H: H * 0.58 };
    const v1 = KB.axes(top, [0, T], [-2.2, 2.2], { xlabel: "t [s]", ylabel: "signal", bottom: 22 });
    const fine = []; for (let i = 0; i <= 2000; i++) fine.push([i / 2000, truth(i / 2000)]);
    KB.path(ctx, v1, fine, c.faint, 1);
    if (N <= 220) xs.forEach((x, i) => KB.dot(ctx, v1, ts[i], x, 2, c.line)); else KB.path(ctx, v1, xs.map((x, i) => [ts[i], x]), c.line, 1);
    if (filt !== "none") KB.path(ctx, v1, ys.map((y, i) => [ts[i], y]), c.acc, 2.5);
    // spectrum of the (unfiltered or filtered) samples
    const sig = filt === "none" ? xs : ys, K = Math.floor(N / 2), mag = [];
    for (let k = 0; k <= K; k++) { let re = 0, im = 0; for (let n = 0; n < N; n++) { const a = (-2 * Math.PI * k * n) / N; re += sig[n] * Math.cos(a); im += sig[n] * Math.sin(a); } mag.push((2 * Math.hypot(re, im)) / N); }
    ctx.save(); ctx.translate(0, H * 0.58);
    const bot = { ...g, H: H * 0.42 };
    const v2 = KB.axes(bot, [0, Math.max(fs / 2, 60)], [0, 1.2], { xlabel: "frequency [Hz]", ylabel: "|X(f)|", top: 10 });
    ctx.fillStyle = c.acc; const bw = Math.max(1.5, (v2.X(1) - v2.X(0)) * 0.8);
    mag.forEach((m, k) => { const f = k / T; ctx.fillRect(v2.X(f) - bw / 2, v2.Y(Math.min(m, 1.2)), bw, v2.Y(0) - v2.Y(Math.min(m, 1.2))); });
    KB.path(ctx, v2, [[fs / 2, 0], [fs / 2, 1.2]], c.red, 1.5, [5, 4]); ctx.fillStyle = c.red; ctx.fillText("Nyquist fs/2", v2.X(fs / 2) + 4, v2.Y(1.1));
    if (fv > 0 && av > 0) { KB.path(ctx, v2, [[fv, 0], [fv, 1.2]], c.amber, 1, [2, 3]); ctx.fillStyle = c.amber; ctx.fillText("true vibration", v2.X(fv) + 4, v2.Y(0.95)); }
    ctx.restore();
    const alias = Math.abs(fv - fs * Math.round(fv / fs));
    w.say(fv > fs / 2 && av > 0
      ? `<b>Aliasing.</b> The ${fv} Hz vibration is above fs/2 = ${fs / 2} Hz, so the samples show it as a fake <b>${alias.toFixed(0)} Hz</b> wobble. No digital filter can remove it now: it must be filtered in analogue before sampling (an anti-aliasing filter), or sampled faster.`
      : `fs/2 = ${fs / 2} Hz, so the ${fv} Hz vibration is captured correctly. ${filt === "none" ? "Turn on a filter to remove it." : `The filter keeps the 2 Hz motion and attenuates the vibration; notice the purple curve lags the grey one: filtering always costs delay.`}`);
  }
});

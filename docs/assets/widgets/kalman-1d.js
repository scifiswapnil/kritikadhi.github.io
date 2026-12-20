/* 1D Kalman filter: a cart driven by a known (but noisy) speed command, observed by a noisy position sensor.
 * Model:   x_k = x_{k-1} + u_k dt + w,  w ~ N(0, Q)     z_k = x_k + v,  v ~ N(0, R)
 * Usage:   <div class="kb-widget" data-widget="kalman-1d"></div>
 */
KB.register("kalman-1d", (el) => {
  const N = 120, dt = 0.1;
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "zs", label: "True sensor noise σz [m]", min: 0.05, max: 3, step: 0.05, value: 1 },
      { k: "R", label: "Filter's trust in sensor: R = σ²", min: 0.01, max: 9, step: 0.01, value: 1 },
      { k: "Q", label: "Filter's process noise Q", min: 0.0001, max: 1, step: 0.0001, value: 0.02 },
      { k: "seed", button: "New noise" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 3;

  function run() {
    const r = KB.rng(seed);
    let x = 0, xh = 0, P = 4;
    const out = [];
    for (let k = 0; k < N; k++) {
      const t = k * dt;
      const vTrue = 1.5 + Math.sin(t * 0.6);           // what the wheels really do
      const u = vTrue + 0.3 * r.normal();               // what odometry reports
      x += vTrue * dt + 0.03 * r.normal();
      const z = x + w.p.zs * r.normal();
      // predict
      xh = xh + u * dt; P = P + w.p.Q;
      const Pp = P;
      // update
      const K = P / (P + w.p.R);
      xh = xh + K * (z - xh); P = (1 - K) * P;
      out.push({ t, x, z, xh, P, K, Pp });
    }
    return out;
  }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const d = run();
    const ymin = Math.min(...d.map((s) => Math.min(s.x, s.z))) - 1, ymax = Math.max(...d.map((s) => Math.max(s.x, s.z))) + 1;
    const v = KB.axes(g, [0, N * dt], [ymin, ymax], { xlabel: "time [s]", ylabel: "position [m]" });
    // ±2σ band
    ctx.fillStyle = c.line; ctx.globalAlpha = 0.15; ctx.beginPath();
    d.forEach((s, i) => { const y = v.Y(s.xh + 2 * Math.sqrt(s.P)); i ? ctx.lineTo(v.X(s.t), y) : ctx.moveTo(v.X(s.t), y); });
    for (let i = d.length - 1; i >= 0; i--) ctx.lineTo(v.X(d[i].t), v.Y(d[i].xh - 2 * Math.sqrt(d[i].P)));
    ctx.fill(); ctx.globalAlpha = 1;
    d.forEach((s) => KB.dot(ctx, v, s.t, s.z, 2, c.faint));
    KB.path(ctx, v, d.map((s) => [s.t, s.x]), c.fg, 1.5, [5, 4]);
    KB.path(ctx, v, d.map((s) => [s.t, s.xh]), c.line, 2.4);
    const rms = (f) => Math.sqrt(d.slice(10).reduce((a, s) => a + (f(s) - s.x) ** 2, 0) / (d.length - 10));
    w.say(`<span style="color:${c.faint}">●</span> measurements z &nbsp; <b>- -</b> truth &nbsp; <span style="color:${c.line}">━</span> estimate ± 2σ<br>` +
      `error of raw sensor ${rms((s) => s.z).toFixed(2)} m · error of filter ${rms((s) => s.xh).toFixed(2)} m · ` +
      `steady-state gain K = ${d[N - 1].K.toFixed(3)}`);
  }
});

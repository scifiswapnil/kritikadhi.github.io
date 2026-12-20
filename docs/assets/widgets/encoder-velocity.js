/* Speed from an incremental encoder by counting ticks in a fixed window ("M method").
 *   counts per revolution  C = PPR × (4 with quadrature decoding)
 *   ω̂ = 2π Δn / (C Ts)     resolution  Δω = 2π / (C Ts)
 * Usage: <div class="kb-widget" data-widget="encoder-velocity"></div>
 */
KB.register("encoder-velocity", (el) => {
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "ppr", label: "Encoder lines (PPR)", min: 16, max: 2048, step: 16, value: 512 },
      { k: "quad", label: "Quadrature ×4 decoding", check: true, value: true },
      { k: "fs", label: "Control loop rate [Hz]", min: 10, max: 2000, step: 10, value: 100 },
      { k: "vmax", label: "Peak wheel speed [rad/s]", min: 0.5, max: 50, step: 0.5, value: 5 },
    ],
  }, draw);

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const C = w.p.ppr * (w.p.quad ? 4 : 1), Ts = 1 / w.p.fs, T = 2;
    const omega = (t) => w.p.vmax * Math.sin((Math.PI * t) / T);           // slow start, peak, slow stop
    const angle = (t) => ((w.p.vmax * T) / Math.PI) * (1 - Math.cos((Math.PI * t) / T));
    const truth = [], est = [];
    let nPrev = 0, err = 0, cnt = 0;
    for (let k = 1; k * Ts <= T; k++) {
      const t = k * Ts, n = Math.floor((angle(t) * C) / (2 * Math.PI));
      const wh = (2 * Math.PI * (n - nPrev)) / (C * Ts);
      est.push([t - Ts, wh], [t, wh]);
      err += (wh - omega(t - Ts / 2)) ** 2; cnt++;
      nPrev = n;
    }
    for (let t = 0; t <= T; t += 0.005) truth.push([t, omega(t)]);
    const res = (2 * Math.PI) / (C * Ts);
    const ymax = Math.max(w.p.vmax, ...est.map((q) => q[1])) * 1.1;
    const v = KB.axes(g, [0, T], [0, ymax], { xlabel: "time [s]", ylabel: "speed [rad/s]" });
    KB.path(ctx, v, est, c.line, 1.6);
    KB.path(ctx, v, truth, c.fg, 1.5, [5, 4]);
    const rpm = (res * 60) / (2 * Math.PI);
    w.say(`<b>- -</b> true speed &nbsp; <span style="color:${c.line}">━</span> ticks counted per loop × 2π/(C·Ts)<br>` +
      `C = ${C} counts/rev → angle resolution ${(360 / C).toFixed(3)}° · speed resolution <b>${res.toFixed(3)} rad/s</b> (${rpm.toFixed(1)} rpm) · ` +
      `RMS speed error ${Math.sqrt(err / cnt).toFixed(3)} rad/s. Slow loops or few counts make low speeds look jerky.`);
  }
});

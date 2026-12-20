/* Downward optical flow sensor on a drone.
 *   measured flow  φ = v / h + ω        (rad/s; ω = pitch rate, the camera rotating also moves the image)
 *   velocity       v̂ = h_meas (φ - ω_gyro)
 * Usage: <div class="kb-widget" data-widget="optical-flow"></div>
 */
KB.register("optical-flow", (el) => {
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "h", label: "Height above ground [m]", min: 0.2, max: 20, step: 0.1, value: 2 },
      { k: "he", label: "Range sensor error [%]", min: -30, max: 30, step: 1, value: 0 },
      { k: "sf", label: "Flow noise σ [rad/s]", min: 0, max: 0.3, step: 0.01, value: 0.05 },
      { k: "comp", label: "Subtract gyro rate", check: true, value: true },
      { k: "seed", button: "New noise" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 4;

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const r = KB.rng(seed), T = 10, dt = 0.02;
    const truth = [], est = [];
    let err = 0, n = 0;
    for (let t = 0; t <= T; t += dt) {
      // drone pitches to speed up and slow down: v follows a smooth profile, pitch rate leads it
      const v = 1.5 * Math.sin((2 * Math.PI * t) / 5) + 0.6 * Math.sin((2 * Math.PI * t) / 1.7);
      const jerkish = -1.5 * ((2 * Math.PI) / 5) ** 2 * Math.sin((2 * Math.PI * t) / 5) - 0.6 * ((2 * Math.PI) / 1.7) ** 2 * Math.sin((2 * Math.PI * t) / 1.7);
      const omega = jerkish / 9.81;                       // pitch rate ≈ d/dt (a / g) for small angles
      const flow = v / w.p.h + omega + w.p.sf * r.normal();
      const hm = w.p.h * (1 + w.p.he / 100);
      const vh = hm * (flow - (w.p.comp ? omega + 0.01 * r.normal() : 0));
      truth.push([t, v]); est.push([t, vh]);
      err += (vh - v) ** 2; n++;
    }
    const lim = Math.max(3, ...est.map((q) => Math.abs(q[1]))) * 1.05;
    const v = KB.axes(g, [0, T], [-lim, lim], { xlabel: "time [s]", ylabel: "forward speed [m/s]" });
    KB.path(ctx, v, est, c.line, 1.4);
    KB.path(ctx, v, truth, c.fg, 1.8, [5, 4]);
    w.say(`<b>- -</b> true speed &nbsp; <span style="color:${c.line}">━</span> speed from the flow sensor · RMS error <b>${Math.sqrt(err / n).toFixed(2)} m/s</b><br>` +
      `Flow noise turns into speed noise × height: ${w.p.sf} rad/s at ${w.p.h} m is ${(w.p.sf * w.p.h).toFixed(2)} m/s. ` +
      `A height error scales the speed by the same percentage. Without the gyro, every pitch change looks like motion.`);
  }
});

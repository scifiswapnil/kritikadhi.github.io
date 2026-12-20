/* PWM: a microcontroller pin switches between 0 and V_supply; the load (a motor, an LED, an RC filter) averages it.
 *   V_avg = D · V_supply,   motor current obeys  L di/dt = V(t) − R i  → ripple shrinks as f_pwm grows relative to R/L
 */
KB.register("pwm-duty", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "Top: the pin voltage (square wave). Bottom: the current in a motor winding (an R-L load), which smooths the pulses.",
    controls: [
      { k: "d", label: "duty cycle D [%]", min: 0, max: 100, step: 1, value: 40 },
      { k: "f", label: "PWM frequency [kHz]", min: 0.2, max: 40, step: 0.2, value: 2 },
      { k: "tau", label: "motor electrical time constant L/R [ms]", min: 0.05, max: 3, step: 0.05, value: 0.5 },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, c, H } = g;
    const D = w.p.d / 100, f = w.p.f * 1000, tau = w.p.tau / 1000, Vs = 12, R = 1, T = 5e-3, N = 4000, dt = T / N;
    const pin = [], cur = []; let i = 0;
    // settle first
    for (let k = 0; k < 20000; k++) { const t = k * dt; const on = ((t * f) % 1) < D; i += (dt / tau) * ((on ? Vs : 0) / R - i); }
    for (let k = 0; k <= N; k++) {
      const t = k * dt, on = ((t * f) % 1) < D; i += (dt / tau) * ((on ? Vs : 0) / R - i);
      pin.push([t * 1000, on ? Vs : 0]); cur.push([t * 1000, i]);
    }
    const v1 = KB.axes({ ...g, H: H * 0.45 }, [0, 5], [-1, 13], { ylabel: "pin [V]", bottom: 14, nolabels: false });
    KB.path(ctx, v1, pin, c.line, 1.5);
    KB.path(ctx, v1, [[0, D * Vs], [5, D * Vs]], c.acc, 2, [6, 4]); ctx.fillStyle = c.acc; ctx.fillText(`average ${(D * Vs).toFixed(1)} V`, v1.X(3.6), v1.Y(D * Vs) - 4);
    ctx.save(); ctx.translate(0, H * 0.45);
    const lo = Math.min(...cur.map((p) => p[1])), hi = Math.max(...cur.map((p) => p[1]));
    const v2 = KB.axes({ ...g, H: H * 0.55 }, [0, 5], [0, 13], { xlabel: "t [ms]", ylabel: "current [A]", top: 6 });
    KB.path(ctx, v2, cur, c.amber, 2);
    ctx.restore();
    w.say(`average voltage = D·V = <b>${(D * Vs).toFixed(1)} V</b> of 12 V · current ripple ${(hi - lo).toFixed(2)} A peak-to-peak (${hi > 0 ? ((100 * (hi - lo)) / Math.max(1e-6, (hi + lo) / 2)).toFixed(0) : 0}% of the mean) · ` +
      `PWM period ${(1000 / f).toFixed(2)} ms vs L/R ${w.p.tau.toFixed(2)} ms: faster PWM or a slower load gives smoother current. Above ~20 kHz the whine is also out of human hearing.`);
  }
});

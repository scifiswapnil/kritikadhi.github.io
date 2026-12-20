/* Wrist force/torque sensor: the tool's own weight changes the reading as the wrist turns.
 *   gravity in the sensor frame  g_s = R(θ)ᵀ [0, 0, -g]
 *   F = m g_s + F_contact + bias,   τ = r × (m g_s) + ...
 *   compensated: F - m̂ g_s - b̂,     τ - r̂ × (m̂ g_s)
 * Planar version: the wrist pitches by θ about the sensor's y axis.
 * Usage: <div class="kb-widget" data-widget="ft-gravity"></div>
 */
KB.register("ft-gravity", (el) => {
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "m", label: "Tool mass m [kg]", min: 0.1, max: 5, step: 0.1, value: 1.5 },
      { k: "r", label: "Tool centre of mass offset r [cm]", min: 0, max: 20, step: 0.5, value: 8 },
      { k: "mh", label: "Mass the controller assumes m̂ [kg]", min: 0, max: 5, step: 0.1, value: 1.3 },
      { k: "push", label: "Contact push at 180–240° [N]", min: 0, max: 20, step: 0.5, value: 5 },
      { k: "comp", label: "Gravity compensation", check: true, value: true },
    ],
  }, draw);
  const G = 9.81;

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const r = w.p.r / 100, Fx = [], Fz = [], Ty = [];
    let maxErr = 0;
    for (let d = 0; d <= 360; d += 2) {
      const th = (d * Math.PI) / 180;
      // gravity expressed in a sensor frame pitched by θ (z along the tool axis)
      const gx = -G * Math.sin(th), gz = -G * Math.cos(th);
      const contact = d >= 180 && d <= 240 ? w.p.push : 0;          // someone pushes along the tool axis
      let fx = w.p.m * gx, fz = w.p.m * gz + contact;
      let ty = r * w.p.m * gx;                                         // τ_y = z·F_x − x·F_z with r along z
      if (w.p.comp) { fx -= w.p.mh * gx; fz -= w.p.mh * gz; ty -= r * w.p.mh * gx; }
      Fx.push([d, fx]); Fz.push([d, fz]); Ty.push([d, ty * 10]);
      if (!contact) maxErr = Math.max(maxErr, Math.hypot(fx, fz));
    }
    const lim = Math.max(5, ...Fx.concat(Fz, Ty).map((q) => Math.abs(q[1]))) * 1.1;
    const v = KB.axes(g, [0, 360], [-lim, lim], { xlabel: "wrist angle θ [°]", ylabel: "reading [N] / [0.1 N·m]", xstep: 60 });
    ctx.fillStyle = c.amber; ctx.globalAlpha = 0.12; ctx.fillRect(v.X(180), v.Y(lim), v.X(240) - v.X(180), v.Y(-lim) - v.Y(lim)); ctx.globalAlpha = 1;
    KB.path(ctx, v, Fx, c.line, 2);
    KB.path(ctx, v, Fz, c.acc, 2);
    KB.path(ctx, v, Ty, c.green, 1.6, [5, 3]);
    w.say(`<span style="color:${c.line}">━</span> F<sub>x</sub> &nbsp; <span style="color:${c.acc}">━</span> F<sub>z</sub> &nbsp; <span style="color:${c.green}">- -</span> τ<sub>y</sub> (×10) &nbsp; ` +
      `<span style="color:${c.amber}">▮</span> a real ${w.p.push} N push<br>` +
      (w.p.comp
        ? `Left-over force when nothing touches the tool: up to <b>${maxErr.toFixed(2)} N</b> from the ${Math.abs(w.p.m - w.p.mh).toFixed(1)} kg mass error. Can you still see the push?`
        : `Without compensation the tool's weight swings ±${(w.p.m * G).toFixed(1)} N as the wrist turns and buries the ${w.p.push} N push.`));
  }
});

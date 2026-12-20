/* Walking with the linear inverted pendulum model (after PythonRobotics Bipedal/bipedal_planner).
 * Keep the centre of mass at a constant height z_c above the stance foot p:
 *   ẍ = (g / z_c) (x − p),   x(t) = p + (x₀ − p) cosh(t/T_c) + T_c ẋ₀ sinh(t/T_c),   T_c = √(z_c / g)
 * Placing each next foot correctly keeps the walk periodic; the capture point ξ = x + T_c ẋ says where to step to stop.
 */
KB.register("lipm-walk", (el) => {
  const G = 9.81;
  const w = KB.ui(el, {
    height: 330,
    controls: [
      { k: "s", label: "Step length [m]", min: 0.1, max: 0.6, step: 0.01, value: 0.3 },
      { k: "Ts", label: "Step time [s]", min: 0.3, max: 1.2, step: 0.01, value: 0.6 },
      { k: "zc", label: "CoM height z_c [m]", min: 0.4, max: 1.2, step: 0.01, value: 0.8 },
      { k: "push", label: "Push at step 4 [m/s]", min: -0.5, max: 0.5, step: 0.01, value: 0 },
      { k: "adapt", check: true, label: "Re-place feet after a push (capture point)", value: true },
      { k: "go", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  let S, anim;
  function reset() {
    const Tc = Math.sqrt(w.p.zc / G), C = Math.cosh(w.p.Ts / Tc), Sh = Math.sinh(w.p.Ts / Tc), s = w.p.s;
    const v0 = ((s / 2) * (1 + C)) / (Tc * Sh);   // periodic gait: start each step s/2 behind the foot with this speed
    S = { Tc, C, Sh, t: 0, k: 0, p: 0, x0: -s / 2, v0, vNom: v0, feet: [0], com: [], x: -s / 2, v: v0, prevFoot: -s, fell: false };
    if (!anim || !anim.running) anim = KB.loop(w, (dt) => { advance(Math.max(dt, 0.016) * 0.6); draw(); return S.k < 14 && !S.fell; });
  }
  function advance(dt) {
    S.t = Math.min(S.t + dt, w.p.Ts);   // land exactly at the end of the step: the gait is unstable, so timing errors grow
    const { Tc } = S, tt = S.t;
    S.x = S.p + (S.x0 - S.p) * Math.cosh(tt / Tc) + Tc * S.v0 * Math.sinh(tt / Tc);
    S.v = ((S.x0 - S.p) / Tc) * Math.sinh(tt / Tc) + S.v0 * Math.cosh(tt / Tc);
    S.com.push([S.x, S.v]);
    if (Math.abs(S.x - S.p) > 1.0) S.fell = true;
    if (tt >= w.p.Ts) {   // switch support foot
      S.k++; let v = S.v; if (S.k === 4) v += w.p.push;
      // nominal next foot is one step ahead. With adaptation, step where the capture point says the
      // nominal gait would put it: p_next = ξ − (T_c v_nom − s/2), which equals p + s when nothing went wrong.
      let pn = S.p + w.p.s;
      if (w.p.adapt) pn = S.x + Tc * v - (Tc * S.vNom - w.p.s / 2);
      S.prevFoot = S.p; S.p = pn; S.x0 = S.x; S.v0 = v; S.t = 0; S.feet.push(S.p);
    }
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const span = 2.4, cx = S.x;
    const v = KB.view({ x: 10, y: 10, w: W - 20, h: H * 0.62 }, [cx - span / 2, cx + span / 2], [-0.05, 1.3], true);
    KB.path(ctx, v, [[cx - 5, 0], [cx + 5, 0]], c.faint, 2);
    S.feet.forEach((f) => { ctx.fillStyle = c.faint; ctx.fillRect(v.X(f - 0.06), v.Y(0) - 3, 0.12 * v.s, 5); });
    const z = w.p.zc, hip = [S.x, z], frac = Math.min(1, S.t / w.p.Ts), swing = S.prevFoot + (S.p + w.p.s - S.prevFoot) * frac;
    const swingFoot = [swing, 0.06 * Math.sin(Math.PI * frac)];
    KB.path(ctx, v, [[S.p, 0], hip], c.line, 4);
    KB.path(ctx, v, [swingFoot, hip], c.acc, 3);
    KB.path(ctx, v, [hip, [S.x, z + 0.35]], c.fg, 3); KB.dot(ctx, v, S.x, z + 0.42, 7, c.fg);
    KB.dot(ctx, v, S.x, z, 6, c.amber);
    const xi = S.x + S.Tc * S.v; KB.dot(ctx, v, xi, 0, 4, c.red); KB.label(ctx, v, xi, 0, "capture point", c.red, -30, 16);
    // phase plot: CoM velocity vs position relative to the stance foot
    const pv = KB.view({ x: 50, y: H * 0.68, w: W - 70, h: H * 0.28 }, [0, Math.max(1, S.com.length)], [0, Math.max(1, ...S.com.map((q) => q[1])) * 1.2]);
    ctx.strokeStyle = c.grid; ctx.strokeRect(pv.box.x, pv.box.y, pv.box.w, pv.box.h);
    KB.path(ctx, pv, S.com.map((q, i) => [i, q[1]]), c.amber, 1.8);
    ctx.fillStyle = c.muted; ctx.fillText("CoM speed over time [m/s]", pv.box.x + 4, pv.box.y + 12);
    w.say(`step ${S.k} · CoM speed ${S.v.toFixed(2)} m/s · T_c = ${S.Tc.toFixed(3)} s${S.fell ? " · <b>fell over</b>: the foot was not placed in time" : ""} · ` +
      `<span style="color:${c.line}">stance leg</span>, <span style="color:${c.acc}">swing leg</span>, <span style="color:${c.amber}">●</span> CoM`);
  }
  reset();
});

/* Solving ẋ = f(x) step by step: a mass-spring-damper, or a pendulum.
 *   spring: ẍ = −(k/m) x − (c/m) ẋ      pendulum: θ̈ = −(g/L) sin θ − c θ̇
 *   Euler:            x ← x + Δt f(x)
 *   semi-implicit:    v ← v + Δt a(x, v);  x ← x + Δt v
 *   RK4:              four slope samples per step, weighted 1-2-2-1
 * Left: the signal over time against a fine reference. Right: the phase portrait (position vs velocity).
 */
KB.register("ode-solver", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "Grey: a very fine reference solution. Colour: the chosen method with step Δt. Right: the same motion as a path in (position, velocity) space.",
    controls: [
      { k: "sys", label: "System", options: ["mass-spring-damper", "pendulum"], value: "mass-spring-damper" },
      { k: "m", label: "Method", options: ["Euler", "semi-implicit Euler", "RK4"], value: "Euler" },
      { k: "dt", label: "step Δt [s]", min: 0.005, max: 0.5, step: 0.005, value: 0.1 },
      { k: "damp", label: "damping c", min: 0, max: 2, step: 0.05, value: 0 },
      { k: "x0", label: "start position", min: 0.1, max: 3, step: 0.05, value: 1 },
    ],
  }, draw);
  const k = 4; // spring stiffness / mass, ω = 2 rad/s;  pendulum g/L = 4 too
  function f(s, sys, c) { const [x, v] = s; return [v, sys === "pendulum" ? -k * Math.sin(x) - c * v : -k * x - c * v]; }
  function step(s, dt, m, sys, c) {
    if (m === "Euler") { const d = f(s, sys, c); return [s[0] + dt * d[0], s[1] + dt * d[1]]; }
    if (m === "semi-implicit Euler") { const a = f(s, sys, c)[1]; const v = s[1] + dt * a; return [s[0] + dt * v, v]; }
    const k1 = f(s, sys, c), k2 = f([s[0] + dt / 2 * k1[0], s[1] + dt / 2 * k1[1]], sys, c),
      k3 = f([s[0] + dt / 2 * k2[0], s[1] + dt / 2 * k2[1]], sys, c), k4 = f([s[0] + dt * k3[0], s[1] + dt * k3[1]], sys, c);
    return [s[0] + dt / 6 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]), s[1] + dt / 6 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])];
  }
  const energy = (s, sys) => sys === "pendulum" ? 0.5 * s[1] ** 2 + k * (1 - Math.cos(s[0])) : 0.5 * s[1] ** 2 + 0.5 * k * s[0] ** 2;
  function draw() {
    const g = w.frame(), { ctx, W, c } = g;
    const { sys, m, dt, damp, x0 } = w.p, T = 10;
    const ref = []; let s = [x0, 0]; const h = 0.001;
    for (let t = 0; t <= T + 1e-9; t += h) { if (Math.round(t / h) % 20 === 0) ref.push([t, s[0], s[1]]); s = step(s, h, "RK4", sys, damp); }
    const num = []; s = [x0, 0];
    for (let i = 0; i * dt <= T + 1e-9; i++) { num.push([i * dt, s[0], s[1]]); s = step(s, dt, m, sys, damp); if (!isFinite(s[0]) || Math.abs(s[0]) > 1e3) break; }
    const lim = Math.max(x0 * 1.6, 0.5), split = W >= 600 ? W * 0.62 : W;
    const v1 = KB.axes(g, [0, T], [-lim, lim], { width: split, xlabel: "t [s]", ylabel: sys === "pendulum" ? "θ [rad]" : "x [m]" });
    ctx.save(); ctx.beginPath(); ctx.rect(v1.box.x, v1.box.y, v1.box.w, v1.box.h); ctx.clip();
    KB.path(ctx, v1, ref.map((r) => [r[0], r[1]]), c.faint, 3);
    KB.path(ctx, v1, num.map((r) => [r[0], r[1]]), c.acc, 2);
    num.forEach((r) => KB.dot(ctx, v1, r[0], r[1], 2, c.acc));
    ctx.restore();
    if (split < W) {
      const vl = lim * 2.2;
      const v2 = KB.view({ x: split + 16, y: 14, w: W - split - 24, h: g.H - 40 }, [-lim, lim], [-vl, vl], true);
      ctx.strokeStyle = c.grid; ctx.strokeRect(v2.box.x, v2.box.y, v2.box.w, v2.box.h);
      KB.path(ctx, v2, [[-lim, 0], [lim, 0]], c.grid, 1); KB.path(ctx, v2, [[0, -vl], [0, vl]], c.grid, 1);
      ctx.save(); ctx.beginPath(); ctx.rect(v2.box.x, v2.box.y, v2.box.w, v2.box.h); ctx.clip();
      KB.path(ctx, v2, ref.map((r) => [r[1], r[2]]), c.faint, 3);
      KB.path(ctx, v2, num.map((r) => [r[1], r[2]]), c.acc, 1.5);
      ctx.restore();
      ctx.fillStyle = c.muted; ctx.fillText("phase portrait: position →, velocity ↑", v2.box.x, g.H - 10);
    }
    const e0 = energy([x0, 0], sys), e1 = energy(num[num.length - 1].slice(1), sys), er = energy(ref[ref.length - 1].slice(1), sys);
    const drift = isFinite(e1) ? ((e1 / e0 - 1) * 100) : Infinity;
    w.say(`${num.length - 1} steps of ${dt.toFixed(3)} s · energy after 10 s: method ${isFinite(e1) ? e1.toFixed(3) : "∞"} vs truth ${er.toFixed(3)} ` +
      `(${isFinite(drift) ? (drift >= 0 ? "+" : "") + drift.toFixed(0) + "%" : "blew up"}) · stability limit for Euler on an undamped oscillator: <b>none</b> (it always gains energy); RK4 is stable up to Δt ≈ ${(2.83 / 2).toFixed(2)} s here`);
  }
});

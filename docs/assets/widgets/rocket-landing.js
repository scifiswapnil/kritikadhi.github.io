/* Fuel-optimal powered descent as a convex problem (inspired by PythonRobotics AerialNavigation/rocket_powered_landing,
 * which solves the full 6-DoF problem with successive convexification).
 * Here: a 2D point-mass lander, thrust T_k chosen every Δt, solved with accelerated proximal gradient (FISTA):
 *   min Σ ‖T_k‖ Δt  +  penalties on (landing position, landing velocity, going below ground)
 *   s.t. v_{k+1} = v_k + (T_k / m + g) Δt,  p_{k+1} = p_k + v_{k+1} Δt,  ‖T_k‖ ≤ T_max
 */
KB.register("rocket-landing", (el) => {
  const N = 40, G = -9.81;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "tf", label: "Time to land t_f [s]", min: 6, max: 30, step: 0.5, value: 14 },
      { k: "tw", label: "Max thrust / weight", min: 1.2, max: 4, step: 0.05, value: 2.5 },
      { k: "x0", label: "Start downrange x₀ [m]", min: -400, max: 400, step: 10, value: -250 },
      { k: "vx0", label: "Start horizontal speed [m/s]", min: -60, max: 60, step: 1, value: 25 },
      { k: "play", button: "Fly it" },
    ],
    onChange: () => { solve(); fly(); }, onButton: () => fly(),
  }, null);
  let sol, anim, shown = 0;
  function rollout(T, dt, p0, v0) {
    const P = [p0.slice()], V = [v0.slice()]; let p = p0.slice(), v = v0.slice();
    for (let k = 0; k < N; k++) { v = [v[0] + T[k][0] * dt, v[1] + (T[k][1] + G) * dt]; p = [p[0] + v[0] * dt, p[1] + v[1] * dt]; P.push(p); V.push(v); }
    return { P, V };
  }
  function solve() {
    const dt = w.p.tf / N, Tmax = w.p.tw * 9.81, p0 = [w.p.x0, 500], v0 = [w.p.vx0, -40];
    const wt = 50, wg = 50, lam = dt;   // penalty weights and fuel weight (per unit mass, so T is an acceleration)
    let T = Array.from({ length: N }, () => [0, 9.81]), Y = T.map((t) => t.slice()), tk = 1;
    const Lc = 2 * wt * (N * (N * dt * dt) ** 2 + N * dt * dt) + 2 * wg * N * N * (N * dt * dt) ** 2, step = 1 / Lc;
    const grad = (U) => {
      const { P, V } = rollout(U, dt, p0, v0), pN = P[N], vN = V[N], gr = U.map(() => [0, 0]);
      for (let k = 0; k < N; k++) for (let d = 0; d < 2; d++) gr[k][d] += 2 * wt * (pN[d] * (N - k) * dt * dt + vN[d] * dt);
      for (let j = 1; j <= N; j++) if (P[j][1] < 0) for (let k = 0; k < j; k++) gr[k][1] += 2 * wg * P[j][1] * (j - k) * dt * dt;
      return gr;
    };
    for (let it = 0; it < 4000; it++) {
      const gr = grad(Y), Tn = Y.map((y, k) => {
        const z = [y[0] - step * gr[k][0], y[1] - step * gr[k][1]], n = Math.hypot(z[0], z[1]);
        const shrink = Math.max(0, 1 - (step * lam) / (n || 1e-12)); let t = [z[0] * shrink, z[1] * shrink];   // prox of the fuel term
        const m = Math.hypot(t[0], t[1]); if (m > Tmax) t = [(t[0] * Tmax) / m, (t[1] * Tmax) / m];          // thrust limit
        return t;
      });
      const tn = (1 + Math.sqrt(1 + 4 * tk * tk)) / 2, beta = (tk - 1) / tn;
      Y = Tn.map((t, k) => [t[0] + beta * (t[0] - T[k][0]), t[1] + beta * (t[1] - T[k][1])]); T = Tn; tk = tn;
    }
    const { P, V } = rollout(T, dt, p0, v0);
    sol = { T, P, V, dt, Tmax, fuel: T.reduce((a, t) => a + Math.hypot(t[0], t[1]) * dt, 0) };
  }
  function fly() { if (anim) anim.stop(); shown = 0; anim = KB.loop(w, (fdt) => { shown = Math.min(N, shown + fdt * (N / w.p.tf) * 2); draw(); return shown < N; }); }
  function draw() {
    if (!sol) return;
    const g = w.frame(), { ctx, W, H, c } = g;
    const v = KB.axes(g, [-450, 450], [-20, 560], { equal: true, xlabel: "x [m]", ylabel: "altitude [m]", width: W * 0.7 });
    KB.path(ctx, v, [[-450, 0], [450, 0]], c.faint, 2); ctx.fillStyle = c.green; ctx.fillRect(v.X(-15), v.Y(0), 30 * v.s, 4);
    KB.path(ctx, v, sol.P, c.faint, 1.5, [4, 4]);
    const k = Math.floor(shown); KB.path(ctx, v, sol.P.slice(0, k + 1), c.line, 2.2);
    sol.P.slice(0, N).forEach((p, i) => { if (i > k || i % 2) return; const t = sol.T[i], sc = 2.2; KB.path(ctx, v, [p, [p[0] - t[0] * sc, p[1] - t[1] * sc]], c.amber, 1.5); });
    const p = sol.P[Math.min(k, N)], t = sol.T[Math.min(k, N - 1)], ang = Math.atan2(t[1], t[0]);
    KB.pose(ctx, v, p[0], p[1], ang, c.fg, 11);
    // thrust profile inset
    const x0 = W * 0.72, pv = KB.view({ x: x0 + 10, y: 24, w: W - x0 - 20, h: H - 70 }, [0, w.p.tf], [0, sol.Tmax / 9.81 * 1.1]);
    ctx.strokeStyle = c.grid; ctx.strokeRect(pv.box.x, pv.box.y, pv.box.w, pv.box.h);
    KB.path(ctx, pv, [[0, sol.Tmax / 9.81], [w.p.tf, sol.Tmax / 9.81]], c.red, 1, [4, 4]); KB.path(ctx, pv, [[0, 1], [w.p.tf, 1]], c.faint, 1, [2, 3]);
    KB.path(ctx, pv, sol.T.flatMap((tt, i) => [[i * sol.dt, Math.hypot(...tt) / 9.81], [(i + 1) * sol.dt, Math.hypot(...tt) / 9.81]]), c.amber, 2);
    ctx.fillStyle = c.muted; ctx.fillText("thrust / weight vs time", pv.box.x, 14);
    const end = sol.P[N], ve = sol.V[N], miss = Math.hypot(end[0], end[1]), vmiss = Math.hypot(ve[0], ve[1]);
    w.say(`<span style="color:${c.amber}">↓</span> thrust vectors (exhaust drawn behind the lander) · fuel used Σ‖T‖Δt = ${sol.fuel.toFixed(0)} m/s of Δv · ` +
      (miss < 3 && vmiss < 2 ? `lands ${miss.toFixed(1)} m from the pad at ${vmiss.toFixed(1)} m/s` : `<b>cannot land softly</b> in ${w.p.tf} s with this much thrust (misses by ${miss.toFixed(0)} m at ${vmiss.toFixed(1)} m/s)`));
  }
  solve(); fly();
});

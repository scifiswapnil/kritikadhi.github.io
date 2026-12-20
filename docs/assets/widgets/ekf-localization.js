/* EKF localization (after PythonRobotics Localization/extended_kalman_filter).
 * State x = [x, y, yaw, v]. Input u = [v, yaw rate]. Observation z = [x, y] from a GPS-like sensor.
 *   predict:  x⁻ = f(x, u),  P⁻ = F P Fᵀ + Q        update: K = P⁻Hᵀ(HP⁻Hᵀ+R)⁻¹, x = x⁻ + K(z − Hx⁻)
 */
KB.register("ekf-localization", (el) => {
  const { M } = KB, dt = 0.1;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "gps", label: "GPS noise σ [m]", min: 0.1, max: 3, step: 0.1, value: 0.5 },
      { k: "odo", label: "Odometry noise (yaw rate σ) [deg/s]", min: 0, max: 60, step: 1, value: 30 },
      { k: "every", label: "GPS fix every N steps", min: 1, max: 30, step: 1, value: 1 },
      { k: "reset", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  let S, anim;
  function reset() {
    const r = KB.rng(7);
    S = { r, k: 0, xt: [0, 0, 0, 0], xd: [0, 0, 0, 0], xe: [0, 0, 0, 0], P: M.eye(4, 0.01), ht: [], hd: [], he: [], hz: [] };
    if (!anim || !anim.running) anim = KB.loop(w, () => { for (let i = 0; i < 2; i++) step(); draw(); return S.k < 600; });
  }
  const motion = (x, u) => [x[0] + u[0] * Math.cos(x[2]) * dt, x[1] + u[0] * Math.sin(x[2]) * dt, x[2] + u[1] * dt, u[0]];
  function step() {
    const { r } = S, u = [1.0, 0.1];
    const ud = [u[0] + 1.0 * r.normal(), u[1] + (w.p.odo * Math.PI / 180) * r.normal()];
    S.xt = motion(S.xt, u); S.xd = motion(S.xd, ud);
    // predict
    const th = S.xe[2], v = ud[0];
    const F = [[1, 0, -v * Math.sin(th) * dt, Math.cos(th) * dt], [0, 1, v * Math.cos(th) * dt, Math.sin(th) * dt], [0, 0, 1, 0], [0, 0, 0, 1]];
    const Q = [[0.1 ** 2, 0, 0, 0], [0, 0.1 ** 2, 0, 0], [0, 0, (1 * Math.PI / 180) ** 2, 0], [0, 0, 0, 1]];
    S.xe = motion(S.xe, ud);
    S.P = M.add(M.mul(M.mul(F, S.P), M.T(F)), Q);
    // update with GPS
    if (S.k % w.p.every === 0) {
      const z = [S.xt[0] + w.p.gps * r.normal(), S.xt[1] + w.p.gps * r.normal()];
      const H = [[1, 0, 0, 0], [0, 1, 0, 0]], R = M.eye(2, w.p.gps ** 2);
      const Sm = M.add(M.mul(M.mul(H, S.P), M.T(H)), R);
      const K = M.mul(M.mul(S.P, M.T(H)), M.inv(Sm));
      const y = [z[0] - S.xe[0], z[1] - S.xe[1]];
      S.xe = S.xe.map((a, i) => a + K[i][0] * y[0] + K[i][1] * y[1]);
      S.P = M.mul(M.sub(M.eye(4), M.mul(K, H)), S.P);
      S.hz.push(z);
    }
    S.ht.push(S.xt.slice(0, 2)); S.hd.push(S.xd.slice(0, 2)); S.he.push(S.xe.slice(0, 2));
    S.k++;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-12, 12], [-2, 22], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    S.hz.slice(-80).forEach((z) => KB.dot(ctx, v, z[0], z[1], 2, c.faint));
    KB.path(ctx, v, S.ht, c.fg, 1.5, [5, 4]);
    KB.path(ctx, v, S.hd, c.amber, 1.5);
    KB.path(ctx, v, S.he, c.line, 2.2);
    KB.ellipse(ctx, v, S.xe[0], S.xe[1], S.P, c.acc, 2, 0.15);
    KB.pose(ctx, v, S.xe[0], S.xe[1], S.xe[2], c.line);
    const e = (h) => { const n = Math.min(h.length, S.ht.length); let s = 0; for (let i = 0; i < n; i++) s += (h[i][0] - S.ht[i][0]) ** 2 + (h[i][1] - S.ht[i][1]) ** 2; return Math.sqrt(s / Math.max(1, n)); };
    w.say(`<b>- -</b> truth &nbsp; <span style="color:${c.amber}">━</span> dead reckoning only &nbsp; <span style="color:${c.line}">━</span> EKF &nbsp; ` +
      `<span style="color:${c.acc}">◯</span> 2σ uncertainty &nbsp; <span style="color:${c.faint}">●</span> GPS<br>` +
      `t = ${(S.k * dt).toFixed(1)} s · RMS error: dead reckoning ${e(S.hd).toFixed(2)} m, EKF ${e(S.he).toFixed(2)} m`);
  }
  reset();
});

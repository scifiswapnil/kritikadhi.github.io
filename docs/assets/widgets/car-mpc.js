/* Model predictive control of a car, after PythonRobotics PathTracking.
 *  "Path tracking MPC"  (model_predictive_speed_and_steer_control): kinematic bicycle, state [x, y, v, yaw],
 *     inputs [acceleration, steering]. Each step the model is linearised along the last prediction,
 *     x_{k+1} = A_k x_k + B_k u_k + c_k, and a horizon of T steps is optimised:
 *     min Σ (x_k - r_k)ᵀ Q (x_k - r_k) + u_kᵀ R u_k        (here solved by a Riccati sweep; limits are applied by clipping
 *     instead of the QP solver the original uses)
 *  "Nonlinear MPC, growing horizon" (cgmres_nmpc): unicycle with inputs [acceleration, yaw rate] driven to a goal pose.
 *     The horizon grows as T(t) = T_f (1 - e^{-αt}) and the optimal inputs are not re-solved from scratch: they are
 *     updated once per control step from the previous solution (the continuation idea behind C/GMRES; the update
 *     here is a Gauss-Newton/iLQR step rather than GMRES).
 * Usage: <div class="kb-widget" data-widget="car-mpc"></div>
 */
KB.register("car-mpc", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "mode", label: "Controller", options: ["Path tracking MPC", "Nonlinear MPC, growing horizon"], value: "Path tracking MPC" },
      { k: "T", label: "Horizon steps T", min: 2, max: 15, step: 1, value: 6 },
      { k: "q", label: "Tracking weight Q (vs input R)", min: 0.1, max: 10, step: 0.1, value: 1 },
      { k: "vref", label: "Target speed [km/h] (tracking)", min: 5, max: 40, step: 1, value: 15 },
      { k: "go", button: "Restart" },
    ],
    onButton: () => start(), onChange: () => start(),
  }, null);
  const M = KB.M, WB = 2.5, DT = 0.2, MAXS = (45 * Math.PI) / 180, MAXDS = (30 * Math.PI) / 180, MAXA = 1;
  let st, anim;

  // ---- reference course: a smooth S-bend then a loop back, sampled every 0.5 m
  const course = (() => { const pts = []; let x = 0, y = 0, yaw = 0;
    for (let s = 0; s < 120; s += 0.5) { const k = 0.06 * Math.sin(s / 12) + (s > 70 ? 0.05 : 0); yaw += k * 0.5; x += 0.5 * Math.cos(yaw); y += 0.5 * Math.sin(yaw); pts.push([x, y, yaw]); }
    return pts; })();

  // ---- LQ sweep for x_{k+1} = A_k x + B_k u + c_k, cost (x - r)ᵀQ(x - r) + uᵀRu; returns u sequence from x0
  function lqSweep(As, Bs, cs, refs, Q, R, Qf, x0, n) {
    const N = As.length; let P = Qf, p = M.col(M.flat(M.mul(Qf, M.col(refs[N]))).map((v) => -v));
    const Ks = [], ks = [];
    for (let k = N - 1; k >= 0; k--) {
      const A = As[k], B = Bs[k], c = M.col(cs[k]), BT = M.T(B), AT = M.T(A);
      const Pc_p = M.add(M.mul(P, c), p);
      const Quu = M.add(R, M.mul(M.mul(BT, P), B)), Qux = M.mul(M.mul(BT, P), A), qu = M.mul(BT, Pc_p);
      const iQ = M.inv(Quu), K = M.scale(M.mul(iQ, Qux), -1), kf = M.scale(M.mul(iQ, qu), -1);
      const Pn = M.sub(M.add(Q, M.mul(M.mul(AT, P), A)), M.mul(M.mul(M.T(Qux), iQ), Qux));
      const pn = M.add(M.add(M.col(M.flat(M.mul(Q, M.col(refs[k]))).map((v) => -v)), M.mul(AT, Pc_p)), M.mul(M.T(Qux), kf));
      P = Pn.map((r, i) => r.map((v, j) => (v + Pn[j][i]) / 2)); p = pn; Ks[k] = K; ks[k] = kf;
    }
    return { Ks, ks };
  }

  // ---- path tracking: bicycle model and its linearisation (same as PythonRobotics get_linear_model_matrix)
  function bike(s, a, d) { d = Math.max(-MAXS, Math.min(MAXS, d)); return [s[0] + s[2] * Math.cos(s[3]) * DT, s[1] + s[2] * Math.sin(s[3]) * DT, s[2] + a * DT, s[3] + (s[2] / WB) * Math.tan(d) * DT]; }
  function linBike(v, phi, d) {
    const A = [[1, 0, DT * Math.cos(phi), -DT * v * Math.sin(phi)], [0, 1, DT * Math.sin(phi), DT * v * Math.cos(phi)], [0, 0, 1, 0], [0, 0, (DT * Math.tan(d)) / WB, 1]];
    const B = [[0, 0], [0, 0], [DT, 0], [0, (DT * v) / (WB * Math.cos(d) ** 2)]];
    const c = [DT * v * Math.sin(phi) * phi, -DT * v * Math.cos(phi) * phi, 0, (-DT * v * d) / (WB * Math.cos(d) ** 2)];
    return { A, B, c };
  }
  function refTraj(s, T, vref) {
    let bi = st.idx, bd = Infinity;
    for (let i = st.idx; i < Math.min(course.length, st.idx + 30); i++) { const d = Math.hypot(course[i][0] - s[0], course[i][1] - s[1]); if (d < bd) { bd = d; bi = i; } }
    st.idx = bi; const out = []; let travel = 0;
    for (let k = 0; k <= T; k++) { const i = Math.min(course.length - 1, bi + Math.round(travel / 0.5)); let yaw = course[i][2];
      while (yaw - s[3] > Math.PI) yaw -= 2 * Math.PI; while (yaw - s[3] < -Math.PI) yaw += 2 * Math.PI;
      out.push([course[i][0], course[i][1], i >= course.length - 4 ? 0 : vref, yaw]); travel += Math.abs(s[2]) * DT + 0.05; }
    return out;
  }
  function stepTracking() {
    const T = w.p.T, vref = w.p.vref / 3.6, s = st.s, refs = refTraj(s, T, vref);
    const Q = [[w.p.q, 0, 0, 0], [0, w.p.q, 0, 0], [0, 0, 0.5 * w.p.q, 0], [0, 0, 0, 0.5 * w.p.q]], R = [[0.01, 0], [0, 1]];   // steering weight 1 stands in for the original's steering-rate cost Rd
    let us = st.us && st.us.length === T ? st.us.slice(1).concat([st.us[T - 1]]) : Array.from({ length: T }, () => [0, 0]);
    let xs = [];
    for (let it = 0; it < 3; it++) {   // iterate linearisation (MAX_ITER = 3 in the original)
      xs = [s]; for (let k = 0; k < T; k++) xs.push(bike(xs[k], us[k][0], us[k][1]));
      const lin = xs.slice(0, T).map((x, k) => linBike(x[2], x[3], us[k][1]));
      const { Ks, ks } = lqSweep(lin.map((l) => l.A), lin.map((l) => l.B), lin.map((l) => l.c), refs, Q, R, Q, s);
      let x = s.slice(); const nu = [];
      for (let k = 0; k < T; k++) {
        let u = M.flat(M.add(M.mul(Ks[k], M.col(x)), ks[k]));
        const prevD = k ? nu[k - 1][1] : st.lastD;
        u = [Math.max(-MAXA, Math.min(MAXA, u[0])), Math.max(prevD - MAXDS * DT, Math.min(prevD + MAXDS * DT, Math.max(-MAXS, Math.min(MAXS, u[1]))))];
        nu.push(u); const l = lin[k]; x = M.flat(M.add(M.add(M.mul(l.A, M.col(x)), M.mul(l.B, M.col(u))), M.col(l.c)));
      }
      us = nu;
    }
    xs = [s]; for (let k = 0; k < T; k++) xs.push(bike(xs[k], us[k][0], us[k][1]));
    st.us = us; st.pred = xs; st.lastD = us[0][1];
    st.s = bike(s, us[0][0], us[0][1]); st.t += DT; st.trail.push(st.s);
    const e = Math.min(...course.map((p) => Math.hypot(p[0] - st.s[0], p[1] - st.s[1])));
    st.errs.push(e); st.d = us[0][1];
    return st.idx < course.length - 3 && st.t < 80;
  }

  // ---- growing-horizon NMPC: unicycle to the goal pose (0, 0, 0) like cgmres_nmpc
  const H = 10, Tf = 1.0, ALPHA = 0.5, h = 0.02;
  const uni = (s, u, dt) => [s[0] + s[3] * Math.cos(s[2]) * dt, s[1] + s[3] * Math.sin(s[2]) * dt, s[2] + u[1] * dt, s[3] + u[0] * dt];
  function linUni(s, dt) {
    return { A: [[1, 0, -s[3] * Math.sin(s[2]) * dt, Math.cos(s[2]) * dt], [0, 1, s[3] * Math.cos(s[2]) * dt, Math.sin(s[2]) * dt], [0, 0, 1, 0], [0, 0, 0, 1]],
      B: [[0, 0], [0, 0], [0, dt], [dt, 0]] };
  }
  function stepNmpc() {
    const dt = (Tf * (1 - Math.exp(-ALPHA * st.t))) / H || 1e-3, s = st.s;
    const q = w.p.q, Q = [[q, 0, 0, 0], [0, q, 0, 0], [0, 0, q, 0], [0, 0, 0, q]], Qf = M.scale(Q, 1), R = [[1, 0], [0, 1]];
    let us = st.us || Array.from({ length: H }, () => [0, 0]);
    const xs = [s]; for (let k = 0; k < H; k++) xs.push(uni(xs[k], us[k], dt));
    // one Gauss-Newton update of the whole input sequence about the current guess (the continuation step)
    const lin = xs.slice(0, H).map((x) => linUni(x, dt));
    const cs = xs.slice(0, H).map((x, k) => { const fx = uni(x, us[k], dt), l = lin[k]; return M.flat(M.sub(M.col(fx), M.add(M.mul(l.A, M.col(x)), M.mul(l.B, M.col(us[k]))))); });
    const refs = Array.from({ length: H + 1 }, () => [0, 0, 0, 0]);
    const Qs = M.scale(Q, dt);  // running cost scales with the (growing) step
    const { Ks, ks } = lqSweep(lin.map((l) => l.A), lin.map((l) => l.B), cs, refs, Qs, M.scale(R, dt), Qf, s);
    let x = s.slice(); const nu = [], pred = [s];
    for (let k = 0; k < H; k++) { let u = M.flat(M.add(M.mul(Ks[k], M.col(x)), ks[k])); u = [Math.max(-1, Math.min(1, u[0])), Math.max(-1.5, Math.min(1.5, u[1]))];
      nu.push(u); x = uni(x, u, dt); pred.push(x); }
    st.us = nu; st.pred = pred; st.horizon = H * dt;
    for (let i = 0; i < 10; i++) st.s = uni(st.s, nu[0], h);   // apply for 0.2 s of plant time
    st.t += 10 * h; st.trail.push(st.s); st.errs.push(Math.hypot(st.s[0], st.s[1]));
    return st.t < 20;
  }

  function start() {
    if (anim) anim.stop();
    const track = w.p.mode === "Path tracking MPC";
    st = track ? { s: [0, -1, 0, 0], idx: 0, us: null, pred: [], trail: [[0, -1]], t: 0, errs: [], lastD: 0, track }
      : { s: [-4.5, 1.5, 0.25, -1.0], us: null, pred: [], trail: [[-4.5, 1.5]], t: 0, errs: [], track };
    let acc = 0;
    anim = KB.loop(w, (dt) => { acc += dt; let go = true; while (acc > 0.05) { acc -= 0.05; go = track ? stepTracking() : stepNmpc(); if (!go) break; } draw(); return go; });
  }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const pts = st.track ? course : [[-6, -3], [2, 3]];
    const xr = st.track ? [Math.min(...course.map((p) => p[0])) - 5, Math.max(...course.map((p) => p[0])) + 5] : [-6, 2];
    const yr = st.track ? [Math.min(...course.map((p) => p[1])) - 6, Math.max(...course.map((p) => p[1])) + 6] : [-2.5, 3];
    const v = KB.view({ x: 6, y: 6, w: g.W - 12, h: g.H - 12 }, xr, yr, true);
    if (st.track) KB.path(ctx, v, course.map((p) => [p[0], p[1]]), c.faint, 6);
    else { ctx.strokeStyle = c.grid; KB.path(ctx, v, [[-6, 0], [2, 0]], c.grid, 1); KB.path(ctx, v, [[0, -2.5], [0, 3]], c.grid, 1); KB.pose(ctx, v, 0, 0, 0, c.acc, 12, false); }
    KB.path(ctx, v, st.trail.map((p) => [p[0], p[1]]), c.line, 2);
    st.pred.forEach((p) => KB.dot(ctx, v, p[0], p[1], 2.5, c.red));
    const s = st.s; KB.pose(ctx, v, s[0], s[1], st.track ? s[3] : s[2], c.line, 11);
    const rms = st.errs.length ? Math.sqrt(st.errs.reduce((a, e) => a + e * e, 0) / st.errs.length) : 0;
    w.say(st.track
      ? `<span style="color:${c.red}">●</span> predicted horizon (${w.p.T} steps × ${DT}s) · t = ${st.t.toFixed(1)} s · speed ${(s[2] * 3.6).toFixed(1)} km/h · ` +
        `steering ${((st.d || 0) * 180 / Math.PI).toFixed(1)}° · RMS distance from path <b>${rms.toFixed(2)} m</b><br>` +
        `Limits: |a| ≤ 1 m/s², |δ| ≤ 45°, steering rate ≤ 30°/s. A longer horizon starts each turn earlier.`
      : `Goal pose at the origin (open arrow). t = ${st.t.toFixed(1)} s · horizon T(t) = ${(st.horizon || 0).toFixed(2)} s, growing toward ${Tf} s · distance to goal <b>${Math.hypot(s[0], s[1]).toFixed(2)} m</b><br>` +
        `The robot starts reversing at 1 m/s. Each 0.2 s the input plan is updated once from the last one instead of being solved from scratch.`);
  }
  start();
});

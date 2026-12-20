/* Path tracking controllers for a car (after PythonRobotics PathTracking/pure_pursuit, stanley_control,
 * rear_wheel_feedback_control, lqr_steer_control and lqr_speed_steer_control).
 *   pure pursuit:  δ = atan(2 L sin α / L_d)                (chase a point L_d ahead on the path)
 *   Stanley:       δ = θ_e + atan(k e / v)                   (front axle heading error + cross-track error)
 *   rear wheel:    ω = v κ cos θ_e / (1 − κ e) − K_θ |v| θ_e − K_e v e sin θ_e / θ_e,  δ = atan(L ω / v)
 *   LQR:           δ = atan(L κ) − K [e, ė, θ_e, θ̇_e]ᵀ       (Riccati gain on a linear error model)
 */
KB.register("path-tracking", (el) => {
  const L = 2.9, dt = 0.05, MAXD = 0.6;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "ctl", label: "Controller", options: ["Pure pursuit", "Stanley", "Rear-wheel feedback", "LQR steering"], value: "Pure pursuit" },
      { k: "v", label: "Target speed [m/s]", min: 1, max: 20, step: 0.5, value: 8 },
      { k: "gain", label: "Main gain (L_d / k / K_e / Q_e)", min: 0.1, max: 5, step: 0.05, value: 1 },
      { k: "off", label: "Start offset from the path [m]", min: -5, max: 5, step: 0.1, value: 2 },
      { k: "go", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  // course: smooth closed loop through waypoints (Catmull-Rom), with heading and curvature per point
  const WPS = [[0, 0], [30, 0], [50, 12], [45, 35], [20, 40], [5, 28], [-15, 35], [-30, 18], [-20, 2]];
  const C = []; {
    const n = WPS.length, P = (i) => WPS[(i + n) % n];
    for (let i = 0; i < n; i++) for (let k = 0; k < 40; k++) { const t = k / 40, t2 = t * t, t3 = t2 * t, a = P(i - 1), b = P(i), c = P(i + 1), d = P(i + 2);
      C.push([0, 1].map((j) => 0.5 * (2 * b[j] + (-a[j] + c[j]) * t + (2 * a[j] - 5 * b[j] + 4 * c[j] - d[j]) * t2 + (-a[j] + 3 * b[j] - 3 * c[j] + d[j]) * t3))); }
    let s = 0; C.forEach((p, i) => { const q = C[(i + 1) % C.length], r = C[(i - 1 + C.length) % C.length];
      p.yaw = Math.atan2(q[1] - p[1], q[0] - p[0]); if (i) s += Math.hypot(p[0] - r[0], p[1] - r[1]); p.s = s;
      const y1 = Math.atan2(p[1] - r[1], p[0] - r[0]), ds = Math.hypot(q[0] - r[0], q[1] - r[1]) / 2; p.k = KB.wrap(p.yaw - y1) / (ds || 1); });
  }
  let S, anim;
  function nearest(x, y, from) { let bi = from, bd = Infinity; for (let k = -10; k < 60; k++) { const i = (from + k + C.length) % C.length, d = (C[i][0] - x) ** 2 + (C[i][1] - y) ** 2; if (d < bd) { bd = d; bi = i; } } return bi; }
  function cross(x, y, i) { const p = C[i]; return -Math.sin(p.yaw) * (x - p[0]) + Math.cos(p.yaw) * (y - p[1]); }   // + = left of path
  function lqrK(v) {   // linear error model e, ė, θe, θ̇e (as in lqr_steer_control), solved by Riccati iteration
    const A = [[1, dt, 0, 0], [0, 0, v, 0], [0, 0, 1, dt], [0, 0, 0, 0]], B = [[0], [0], [0], [v / L]], Q = [[w.p.gain, 0, 0, 0], [0, 0, 0, 0], [0, 0, 1, 0], [0, 0, 0, 0]], R = 1, { M } = KB;
    let P = Q; for (let i = 0; i < 300; i++) { const BtP = M.mul(M.T(B), P), G = R + M.mul(BtP, B)[0][0], K = M.scale(M.mul(BtP, A), 1 / G); P = M.add(Q, M.sub(M.mul(M.mul(M.T(A), P), A), M.mul(M.mul(M.T(A), M.mul(P, B)), K))); }
    const BtP = M.mul(M.T(B), P); return M.scale(M.mul(BtP, A), 1 / (R + M.mul(BtP, B)[0][0]))[0];
  }
  function reset() {
    S = { x: C[0][0] - Math.sin(C[0].yaw) * w.p.off, y: C[0][1] + Math.cos(C[0].yaw) * w.p.off, th: C[0].yaw, v: 2, i: 0, trail: [], errs: [], la: null, d: 0, pe: 0, pth: 0, t: 0, lap: false };
    if (!anim || !anim.running) anim = KB.loop(w, (fdt) => { for (let t = 0; t < Math.max(fdt, 0.016) * 2; t += dt) step(); draw(); return true; });
  }
  function step() {
    const g = w.p.gain, v = Math.max(S.v, 0.1); let d;
    S.i = nearest(S.x, S.y, S.i); const p = C[S.i];
    const e = cross(S.x, S.y, S.i), the = KB.wrap(p.yaw - S.th);
    if (w.p.ctl === "Pure pursuit") {
      const Ld = 2 + g * 0.6 * v; let j = S.i; while (Math.hypot(C[j][0] - S.x, C[j][1] - S.y) < Ld) j = (j + 1) % C.length;
      S.la = C[j]; const alpha = KB.wrap(Math.atan2(C[j][1] - S.y, C[j][0] - S.x) - S.th); d = Math.atan2(2 * L * Math.sin(alpha), Ld);
    } else if (w.p.ctl === "Stanley") {
      const fx = S.x + L * Math.cos(S.th), fy = S.y + L * Math.sin(S.th), fi = nearest(fx, fy, S.i), ef = cross(fx, fy, fi);
      d = KB.wrap(C[fi].yaw - S.th) + Math.atan2(-g * ef, v); S.la = C[fi];
    } else if (w.p.ctl === "Rear-wheel feedback") {
      const k = p.k, Kth = 1.0, Ke = 0.5 * g, sinc = Math.abs(the) < 1e-4 ? 1 : Math.sin(the) / the;
      const om = (v * k * Math.cos(the)) / (1 - k * e) + Kth * Math.abs(v) * the - Ke * v * e * sinc;
      d = Math.atan2(L * om, v); S.la = null;
    } else {
      const K = lqrK(v), de = (e - S.pe) / dt, dth = (the - S.pth) / dt;
      d = Math.atan(L * p.k) - K[0] * e - K[1] * de + K[2] * the + K[3] * dth;   // θ_e in the model is car − path, hence the signs S.pe = e; S.pth = the; S.la = null;
    }
    d = Math.max(-MAXD, Math.min(MAXD, d)); S.d = d;
    S.v += 1.0 * (w.p.v - S.v) * dt * 2;
    S.x += S.v * Math.cos(S.th) * dt; S.y += S.v * Math.sin(S.th) * dt; S.th += (S.v / L) * Math.tan(d) * dt; S.t += dt;
    S.trail.push([S.x, S.y]); if (S.trail.length > 900) S.trail.shift();
    S.errs.push(Math.abs(e)); if (S.errs.length > 600) S.errs.shift();
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-38, 58], [-6, 46], { equal: true, nolabels: true });
    KB.path(ctx, v, [...C, C[0]], c.faint, 6);
    KB.path(ctx, v, [...C, C[0]], c.card === "#ffffff" ? "#fff" : c.card, 1, [6, 6]);
    KB.path(ctx, v, S.trail, c.line, 2);
    if (S.la) { KB.path(ctx, v, [[S.x, S.y], S.la], c.amber, 1, [3, 3]); KB.dot(ctx, v, S.la[0], S.la[1], 4, c.amber); }
    const c0 = Math.cos(S.th), s0 = Math.sin(S.th), Wp = (a, b) => [S.x + a * c0 - b * s0, S.y + a * s0 + b * c0];
    KB.path(ctx, v, [Wp(-1, -1), Wp(L + 1, -1), Wp(L + 1, 1), Wp(-1, 1), Wp(-1, -1)], c.acc, 2);
    const fw = Wp(L, 0); KB.path(ctx, v, [[fw[0] - 0.8 * Math.cos(S.th + S.d), fw[1] - 0.8 * Math.sin(S.th + S.d)], [fw[0] + 0.8 * Math.cos(S.th + S.d), fw[1] + 0.8 * Math.sin(S.th + S.d)]], c.fg, 3);
    const rms = Math.sqrt(S.errs.reduce((a, e) => a + e * e, 0) / Math.max(1, S.errs.length)), mx = Math.max(0, ...S.errs.slice(-400));
    w.say(`${w.p.ctl} · speed ${S.v.toFixed(1)} m/s · steering ${((S.d * 180) / Math.PI).toFixed(1)}° · cross-track error now ${(S.errs[S.errs.length - 1] || 0).toFixed(2)} m, ` +
      `RMS ${rms.toFixed(2)} m, max (recent) ${mx.toFixed(2)} m${S.la ? ` · <span style="color:${c.amber}">●</span> ${w.p.ctl === "Stanley" ? "nearest point to the front axle" : "look-ahead point"}` : ""}`);
  }
  reset();
});

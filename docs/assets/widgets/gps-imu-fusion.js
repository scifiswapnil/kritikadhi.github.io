/* GPS + IMU fusion with an EKF (after PythonRobotics Localization/gps_imu_fusion).
 * State x = [px, py, vx, vy, yaw, bax, bay, bg]. The IMU (20 Hz) drives the prediction, GPS (1 Hz) corrects it.
 *   yaw += (ω_m − b_g) dt,   v += R(yaw)(a_m − b_a) dt,   p += v dt
 */
KB.register("gps-imu-fusion", (el) => {
  const { M } = KB, dt = 0.05, T = 60, GPS_EVERY = 20;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "gps", label: "GPS noise σ [m]", min: 0.2, max: 5, step: 0.1, value: 0.8 },
      { k: "outStart", label: "GPS outage starts at [s]", min: 0, max: 60, step: 1, value: 25 },
      { k: "outLen", label: "GPS outage length [s]", min: 0, max: 30, step: 1, value: 10 },
      { k: "bias", check: true, label: "Estimate IMU biases", value: true },
    ],
  }, draw);
  const TB = [0.04, -0.03, 0.4 * Math.PI / 180];
  function simulate() {
    const r = KB.rng(9);
    let tx = [0, 0, 3, 0, 0];                       // truth px py vx vy yaw
    let io = [0, 0, 3, 0, 0];                       // IMU-only dead reckoning
    let x = [0, 0, 3, 0, 0, 0, 0, 0];
    let P = M.zeros(8, 8); [1, 1, 0.1, 0.1, 0.01, 0.05 ** 2, 0.05 ** 2, (1 * Math.PI / 180) ** 2].forEach((d, i) => (P[i][i] = d));
    const out = { t: [], tr: [], io: [], ek: [], gps: [], bg: [] };
    const nb = w.p.bias ? 8 : 5;
    for (let k = 0; k < T / dt; k++) {
      const t = k * dt, om = 0.35 * Math.sin(0.15 * t), sp = 3;
      // truth: constant speed, varying turn rate. Body acceleration is centripetal.
      tx[4] += om * dt; tx[2] = sp * Math.cos(tx[4]); tx[3] = sp * Math.sin(tx[4]); tx[0] += tx[2] * dt; tx[1] += tx[3] * dt;
      const ab = [0, sp * om];
      const am = [ab[0] + TB[0] + 0.1 * r.normal(), ab[1] + TB[1] + 0.1 * r.normal()], gm = om + TB[2] + 0.3 * Math.PI / 180 * r.normal();
      // IMU only, no bias knowledge
      const prop = (s, ba, bg) => { s[4] += (gm - bg) * dt; const c = Math.cos(s[4]), sn = Math.sin(s[4]);
        const a0 = am[0] - ba[0], a1 = am[1] - ba[1]; s[2] += (c * a0 - sn * a1) * dt; s[3] += (sn * a0 + c * a1) * dt; s[0] += s[2] * dt; s[1] += s[3] * dt; };
      prop(io, [0, 0], 0);
      // EKF predict
      const yaw = x[4] + (gm - x[7]) * dt, c = Math.cos(yaw), sn = Math.sin(yaw), a0 = am[0] - x[5], a1 = am[1] - x[6];
      prop(x, [x[5], x[6]], x[7]);
      const F = M.eye(8);
      F[0][2] = dt; F[1][3] = dt; F[2][4] = (-sn * a0 - c * a1) * dt; F[3][4] = (c * a0 - sn * a1) * dt;
      if (nb === 8) { F[2][5] = -c * dt; F[2][6] = sn * dt; F[3][5] = -sn * dt; F[3][6] = -c * dt; F[4][7] = -dt; }
      const Q = M.zeros(8, 8); Q[2][2] = Q[3][3] = (0.1 * dt) ** 2; Q[4][4] = (0.3 * Math.PI / 180 * dt) ** 2;
      Q[5][5] = Q[6][6] = 0.002 ** 2 * dt; Q[7][7] = (0.02 * Math.PI / 180) ** 2 * dt;
      P = M.add(M.mul(M.mul(F, P), M.T(F)), Q);
      if (nb === 5) for (let i = 5; i < 8; i++) for (let j = 0; j < 8; j++) { P[i][j] = P[j][i] = 0; x[i] = 0; }
      const outage = t >= w.p.outStart && t < w.p.outStart + w.p.outLen;
      if (k % GPS_EVERY === 0 && !outage) {
        const z = [tx[0] + w.p.gps * r.normal(), tx[1] + w.p.gps * r.normal()];
        const H = M.zeros(2, 8); H[0][0] = H[1][1] = 1;
        const S = M.add(M.mul(M.mul(H, P), M.T(H)), M.eye(2, w.p.gps ** 2));
        const K = M.mul(M.mul(P, M.T(H)), M.inv(S)), y = [z[0] - x[0], z[1] - x[1]];
        x = x.map((a, i) => a + K[i][0] * y[0] + K[i][1] * y[1]);
        P = M.mul(M.sub(M.eye(8), M.mul(K, H)), P);
        out.gps.push(z);
      }
      out.t.push(t); out.tr.push([tx[0], tx[1]]); out.io.push([io[0], io[1]]); out.ek.push([x[0], x[1]]); out.bg.push(x[7]);
    }
    return out;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const d = simulate();
    const xs = d.tr.map((q) => q[0]).concat(d.ek.map((q) => q[0])), ys = d.tr.map((q) => q[1]).concat(d.ek.map((q) => q[1]));
    const pad = 8, xr = [Math.min(...xs) - pad, Math.max(...xs) + pad], yr = [Math.min(...ys) - pad, Math.max(...ys) + pad];
    const v = KB.axes(g, xr, yr, { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    d.gps.forEach((z) => KB.dot(ctx, v, z[0], z[1], 2.2, c.faint));
    ctx.save(); ctx.beginPath(); ctx.rect(v.box.x, v.box.y, v.box.w, v.box.h); ctx.clip();
    KB.path(ctx, v, d.io, c.amber, 1.5);
    ctx.restore();
    KB.path(ctx, v, d.tr, c.fg, 1.5, [5, 4]);
    // highlight the outage stretch on the truth
    const i0 = Math.round(w.p.outStart / dt), i1 = Math.min(d.tr.length, Math.round((w.p.outStart + w.p.outLen) / dt));
    if (i1 > i0) KB.path(ctx, v, d.tr.slice(i0, i1), c.red, 6, null), ctx.globalAlpha = 1;
    KB.path(ctx, v, d.ek, c.line, 2.2);
    const err = (h, a, b) => { let s = 0, n = 0; for (let i = a; i < b; i++) { s += (h[i][0] - d.tr[i][0]) ** 2 + (h[i][1] - d.tr[i][1]) ** 2; n++; } return n ? Math.sqrt(s / n) : 0; };
    w.say(`<b>- -</b> truth (<span style="color:${c.red}">red</span> = GPS outage) &nbsp; <span style="color:${c.amber}">━</span> IMU only &nbsp; ` +
      `<span style="color:${c.line}">━</span> GPS + IMU EKF &nbsp; <span style="color:${c.faint}">●</span> GPS fixes<br>` +
      `RMS error overall: IMU only ${err(d.io, 0, d.tr.length).toFixed(1)} m, fused ${err(d.ek, 0, d.tr.length).toFixed(2)} m · ` +
      `during outage: fused ${err(d.ek, i0, i1).toFixed(2)} m · gyro bias estimate ${(d.bg[d.bg.length - 1] * 180 / Math.PI).toFixed(2)}°/s (true 0.40)`);
  }
});

/* IMU preintegration in a planar world. A robot flies a figure eight; its IMU (gyro + 2-axis accelerometer,
 * 100 Hz, with a constant accelerometer bias) is fused with noisy camera position fixes at keyframes.
 * Between keyframes i and j the IMU samples are summarised once, in the frame of keyframe i:
 *   Δv_ij = Σ ΔR_it (a_t − b) δt,   Δp_ij = Σ [ Δv_it δt + ½ ΔR_it (a_t − b) δt² ]
 * Both are linear in the bias b, so a bias change is a first-order correction, not a re-integration.
 * Factors  p_j = p_i + v_i Δt + R_i Δp_ij,  v_j = v_i + R_i Δv_ij  plus camera fixes form a linear least-squares
 * problem in all keyframe positions, velocities and the bias.
 */
KB.register("imu-preintegration", (el) => {
  const w = KB.ui(el, {
    height: 400,
    controls: [
      { k: "bias", label: "Accelerometer bias [m/s²]", min: 0, max: 0.3, step: 0.01, value: 0.12 },
      { k: "noise", label: "Accelerometer noise [m/s²]", min: 0, max: 0.5, step: 0.01, value: 0.1 },
      { k: "kf", label: "Camera keyframe every [s]", min: 0.5, max: 5, step: 0.1, value: 2 },
      { k: "cam", label: "Camera position noise [cm]", min: 1, max: 50, step: 1, value: 15 },
      { k: "est", check: true, label: "Estimate the bias", value: true },
    ],
  }, draw);
  const HZ = 100, dt = 1 / HZ, TT = 2 * Math.PI / 0.2, w1 = 0.2;
  const rot = (th, v) => [Math.cos(th) * v[0] - Math.sin(th) * v[1], Math.sin(th) * v[0] + Math.cos(th) * v[1]];

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const r = KB.rng(3), n = Math.round(TT * HZ), bias = [w.p.bias * 0.8, -w.p.bias * 0.6], sa = w.p.noise;
    // Truth and IMU samples.
    const P = (t) => [4 * Math.sin(w1 * t), 2.5 * Math.sin(2 * w1 * t)];
    const V = (t) => [4 * w1 * Math.cos(w1 * t), 5 * w1 * Math.cos(2 * w1 * t)];
    const A = (t) => [-4 * w1 * w1 * Math.sin(w1 * t), -10 * w1 * w1 * Math.sin(2 * w1 * t)];
    const TH = (t) => { const v = V(t); return Math.atan2(v[1], v[0]); };
    const truth = [], acc = [], gyro = [];
    let thPrev = TH(0);
    for (let k = 0; k <= n; k++) {
      const t = k * dt, th = TH(t); truth.push([...P(t), th]);
      const ab = rot(-th, A(t)); acc.push([ab[0] + bias[0] + sa * r.normal(), ab[1] + bias[1] + sa * r.normal()]);
      if (k) gyro.push(KB.wrap(th - thPrev) / dt + 0.002 * r.normal()); thPrev = th;
    }
    // Orientation from the gyro (small drift).
    const Rm = [TH(0)]; for (let k = 0; k < n; k++) Rm.push(Rm[k] + gyro[k] * dt);
    // Dead reckoning with raw IMU (no bias knowledge).
    let p = P(0), v = V(0); const dr = [p.slice()];
    for (let k = 0; k < n; k++) { const a = rot(Rm[k], acc[k]); p = [p[0] + v[0] * dt + 0.5 * a[0] * dt * dt, p[1] + v[1] * dt + 0.5 * a[1] * dt * dt]; v = [v[0] + a[0] * dt, v[1] + a[1] * dt]; if (k % 5 === 4) dr.push(p.slice()); }
    // Keyframes and preintegration.
    const step = Math.round(w.p.kf * HZ), kfs = []; for (let k = 0; k <= n; k += step) kfs.push(k);
    const M = kfs.length, nb = w.p.est ? 2 : 0, NX = 4 * M + nb;
    const pre = [];
    for (let m = 0; m + 1 < M; m++) {
      let dv = [0, 0], dp = [0, 0], Jv = [[0, 0], [0, 0]], Jp = [[0, 0], [0, 0]];
      for (let k = kfs[m]; k < kfs[m + 1]; k++) {
        const dth = Rm[k] - Rm[kfs[m]], cs = Math.cos(dth), sn = Math.sin(dth), a = rot(dth, acc[k]);
        dp = [dp[0] + dv[0] * dt + 0.5 * a[0] * dt * dt, dp[1] + dv[1] * dt + 0.5 * a[1] * dt * dt];
        const Rd = [[cs, -sn], [sn, cs]];
        for (let i = 0; i < 2; i++) for (let j = 0; j < 2; j++) Jp[i][j] += Jv[i][j] * dt + 0.5 * Rd[i][j] * dt * dt;
        dv = [dv[0] + a[0] * dt, dv[1] + a[1] * dt];
        for (let i = 0; i < 2; i++) for (let j = 0; j < 2; j++) Jv[i][j] += Rd[i][j] * dt;
      }
      pre.push({ dp, dv, Jp, Jv, T: (kfs[m + 1] - kfs[m]) * dt, th: Rm[kfs[m]] });
    }
    // Camera fixes.
    const sc = w.p.cam / 100, cam = kfs.map((k) => [truth[k][0] + sc * r.normal(), truth[k][1] + sc * r.normal()]);
    // Normal equations. Unknown layout: [p_m(2), v_m(2)] per keyframe, then bias(2).
    const Hm = KB.M.zeros(NX, NX), bv = new Array(NX).fill(0);
    const addRow = (idx, coef, rhs, sig) => { const wt = 1 / (sig * sig); idx.forEach((a, ia) => { bv[a] += coef[ia] * wt * rhs; idx.forEach((b2, ib) => { Hm[a][b2] += coef[ia] * coef[ib] * wt; }); }); };
    cam.forEach((z, m) => { addRow([4 * m], [1], z[0], sc); addRow([4 * m + 1], [1], z[1], sc); });
    pre.forEach((f, m) => {
      const i = 4 * m, j = 4 * (m + 1), cs = Math.cos(f.th), sn = Math.sin(f.th), Ri = [[cs, -sn], [sn, cs]];
      const sp = Math.max(1e-3, sa * f.T ** 1.5 / Math.sqrt(3)), sv = Math.max(1e-3, sa * Math.sqrt(f.T));
      const RdP = [Ri[0][0] * f.dp[0] + Ri[0][1] * f.dp[1], Ri[1][0] * f.dp[0] + Ri[1][1] * f.dp[1]];
      const RdV = [Ri[0][0] * f.dv[0] + Ri[0][1] * f.dv[1], Ri[1][0] * f.dv[0] + Ri[1][1] * f.dv[1]];
      const RJp = KB.M.mul(Ri, f.Jp), RJv = KB.M.mul(Ri, f.Jv);
      for (let d = 0; d < 2; d++) {
        // p_j − p_i − v_i T + R_i Jp b = R_i Δp̂
        const idx = [j + d, i + d, i + 2 + d], coef = [1, -1, -f.T];
        if (nb) { idx.push(4 * M, 4 * M + 1); coef.push(RJp[d][0], RJp[d][1]); }
        addRow(idx, coef, RdP[d], sp);
        const idv = [j + 2 + d, i + 2 + d], cv = [1, -1];
        if (nb) { idv.push(4 * M, 4 * M + 1); cv.push(RJv[d][0], RJv[d][1]); }
        addRow(idv, cv, RdV[d], sv);
      }
    });
    if (nb) { addRow([4 * M], [1], 0, 1); addRow([4 * M + 1], [1], 0, 1); }
    const X = KB.M.flat(KB.M.mul(KB.M.inv(Hm), KB.M.col(bv)));
    const est = kfs.map((_, m) => [X[4 * m], X[4 * m + 1]]);
    // Draw.
    const v0 = KB.axes(g, [-5.5, 5.5], [-3.6, 3.6], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    KB.path(ctx, v0, truth.filter((_, k) => k % 5 === 0), c.fg, 1.3, [5, 4]);
    KB.path(ctx, v0, dr.filter((q) => Math.abs(q[0]) < 30 && Math.abs(q[1]) < 30), c.amber, 1.5);
    cam.forEach((q) => { ctx.strokeStyle = c.muted; ctx.lineWidth = 1; const X0 = v0.X(q[0]), Y0 = v0.Y(q[1]); ctx.beginPath(); ctx.moveTo(X0 - 3, Y0 - 3); ctx.lineTo(X0 + 3, Y0 + 3); ctx.moveTo(X0 + 3, Y0 - 3); ctx.lineTo(X0 - 3, Y0 + 3); ctx.stroke(); });
    // Each keyframe's preintegrated motion, replayed from the estimate so the curve between keyframes shows.
    pre.forEach((f, m) => {
      const pts = []; const p0 = est[m], v0v = [X[4 * m + 2], X[4 * m + 3]], b = nb ? [X[4 * M], X[4 * M + 1]] : [0, 0];
      let pp = [0, 0], vv = [0, 0];
      for (let k = kfs[m]; k <= kfs[m + 1]; k += 5) {
        const tt = (k - kfs[m]) * dt;
        const wp = rot(Rm[kfs[m]], pp); pts.push([p0[0] + v0v[0] * tt + wp[0], p0[1] + v0v[1] * tt + wp[1]]);
        for (let s = 0; s < 5 && k + s < kfs[m + 1]; s++) { const a = rot(Rm[k + s] - Rm[kfs[m]], [acc[k + s][0] - b[0], acc[k + s][1] - b[1]]); pp = [pp[0] + vv[0] * dt + 0.5 * a[0] * dt * dt, pp[1] + vv[1] * dt + 0.5 * a[1] * dt * dt]; vv = [vv[0] + a[0] * dt, vv[1] + a[1] * dt]; }
      }
      KB.path(ctx, v0, pts, c.line, 2);
    });
    est.forEach((q) => KB.dot(ctx, v0, q[0], q[1], 3, c.line));
    const rmsDR = Math.sqrt(dr.reduce((a, q, i) => { const t = truth[Math.min(n, i * 5)]; return a + (q[0] - t[0]) ** 2 + (q[1] - t[1]) ** 2; }, 0) / dr.length);
    const rmsE = Math.sqrt(est.reduce((a, q, m) => a + (q[0] - truth[kfs[m]][0]) ** 2 + (q[1] - truth[kfs[m]][1]) ** 2, 0) / M);
    const rmsC = Math.sqrt(cam.reduce((a, q, m) => a + (q[0] - truth[kfs[m]][0]) ** 2 + (q[1] - truth[kfs[m]][1]) ** 2, 0) / M);
    w.say(`<b>- -</b> truth &nbsp;<span style="color:${c.amber}">━</span> IMU dead reckoning &nbsp;<span style="color:${c.muted}">✕</span> camera fixes &nbsp;<span style="color:${c.line}">━</span> fused estimate (keyframes + preintegrated motion)<br>` +
      `${n} IMU samples summarised into ${M - 1} preintegrated factors · keyframe error <b>${(100 * rmsE).toFixed(1)} cm</b> (camera alone ${(100 * rmsC).toFixed(1)} cm, IMU alone ${rmsDR.toFixed(1)} m)` +
      (nb ? ` · bias estimate (${X[4 * M].toFixed(3)}, ${X[4 * M + 1].toFixed(3)}) vs true (${bias[0].toFixed(3)}, ${bias[1].toFixed(3)})` : ""));
  }
});

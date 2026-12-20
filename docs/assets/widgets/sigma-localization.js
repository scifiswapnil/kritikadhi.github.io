/* EKF, UKF, CKF and EnKF localising the same robot from the same noisy data (after PythonRobotics
 * Localization/extended_kalman_filter, unscented_kalman_filter, cubature_kalman_filter, ensemble_kalman_filter).
 * State x = [x, y, yaw, v], input u = [v, yaw rate] from noisy odometry, observation z = [x, y] from a GPS-like sensor.
 *   EKF : linearise f with its Jacobian F
 *   UKF : push 2n+1 weighted sigma points through f   (α = 0.5, β = 2, κ = 0)
 *   CKF : push 2n equally weighted cubature points ±√n·chol(P) through f
 *   EnKF: push N random ensemble members through f, update each with a perturbed observation
 * Usage: <div class="kb-widget" data-widget="sigma-localization"></div>
 */
KB.register("sigma-localization", (el) => {
  const { M } = KB, dt = 0.1, n = 4;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "gps", label: "GPS noise σ [m]", min: 0.1, max: 4, step: 0.1, value: 1.5 },
      { k: "odo", label: "Yaw-rate noise σ [deg/s]", min: 0, max: 90, step: 1, value: 45 },
      { k: "every", label: "GPS fix every N steps", min: 1, max: 40, step: 1, value: 10 },
      { k: "ens", label: "EnKF ensemble size", min: 5, max: 100, step: 5, value: 20 },
      { k: "reset", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  const NAMES = ["EKF", "UKF", "CKF", "EnKF"];
  let S, anim;
  const motion = (x, u) => [x[0] + u[0] * Math.cos(x[2]) * dt, x[1] + u[0] * Math.sin(x[2]) * dt, x[2] + u[1] * dt, u[0]];
  const Qm = () => [[0.1 ** 2, 0, 0, 0], [0, 0.1 ** 2, 0, 0], [0, 0, ((w.p.odo * Math.PI) / 180 * dt) ** 2 + 1e-4, 0], [0, 0, 0, 1]];
  const H = [[1, 0, 0, 0], [0, 1, 0, 0]];
  function linUpdate(x, P, z, R) {  // the observation is linear, so every filter can use the Kalman update on (x, P)
    const Sm = M.add(M.mul(M.mul(H, P), M.T(H)), R), K = M.mul(M.mul(P, M.T(H)), M.inv(Sm)), y = [z[0] - x[0], z[1] - x[1]];
    return { x: x.map((a, i) => a + K[i][0] * y[0] + K[i][1] * y[1]), P: M.mul(M.sub(M.eye(4), M.mul(K, H)), P) };
  }
  function sigmaPredict(x, P, u, kind) {
    const Lc = M.chol(P), pts = [], wm = [], wc = [];
    if (kind === "UKF") {
      const a = 0.5, b = 2, k = 0, lam = a * a * (n + k) - n, s = Math.sqrt(n + lam);
      pts.push(x); wm.push(lam / (n + lam)); wc.push(lam / (n + lam) + 1 - a * a + b);
      for (let j = 0; j < n; j++) { const col = Lc.map((r) => r[j] * s); pts.push(x.map((v, i) => v + col[i])); pts.push(x.map((v, i) => v - col[i])); wm.push(1 / (2 * (n + lam)), 1 / (2 * (n + lam))); wc.push(1 / (2 * (n + lam)), 1 / (2 * (n + lam))); }
    } else {
      const s = Math.sqrt(n);
      for (let j = 0; j < n; j++) { const col = Lc.map((r) => r[j] * s); pts.push(x.map((v, i) => v + col[i])); pts.push(x.map((v, i) => v - col[i])); wm.push(1 / (2 * n), 1 / (2 * n)); wc.push(1 / (2 * n), 1 / (2 * n)); }
    }
    const Y = pts.map((p) => motion(p, u));
    const mu = [0, 0, 0, 0]; Y.forEach((y, i) => y.forEach((v, j) => (mu[j] += wm[i] * v)));
    let Pn = Qm(); Y.forEach((y, i) => { const d = y.map((v, j) => v - mu[j]); Pn = M.add(Pn, M.scale(d.map((a) => d.map((b2) => a * b2)), wc[i])); });
    return { x: mu, P: Pn };
  }
  function reset() {
    const r = KB.rng(11);
    S = { r, k: 0, xt: [0, 0, 0, 0], xd: [0, 0, 0, 0], f: NAMES.map(() => ({ x: [0, 0, 0, 0], P: M.eye(4, 0.01), h: [] })), ht: [], hd: [], hz: [],
      ens: Array.from({ length: w.p.ens }, () => [0, 0, 0, 0]) };
    if (anim) anim.stop();
    anim = KB.loop(w, () => { for (let i = 0; i < 2; i++) step(); draw(); return S.k < 700; });
  }
  function step() {
    const { r } = S, u = [1.0, 0.1], oq = (w.p.odo * Math.PI) / 180;
    const ud = [u[0] + 0.3 * r.normal(), u[1] + oq * r.normal()];
    S.xt = motion(S.xt, u); S.xd = motion(S.xd, ud);
    const fix = S.k % w.p.every === 0, z = fix ? [S.xt[0] + w.p.gps * r.normal(), S.xt[1] + w.p.gps * r.normal()] : null, R = M.eye(2, w.p.gps ** 2);
    // EKF
    { const f = S.f[0], th = f.x[2], v = ud[0];
      const F = [[1, 0, -v * Math.sin(th) * dt, Math.cos(th) * dt], [0, 1, v * Math.cos(th) * dt, Math.sin(th) * dt], [0, 0, 1, 0], [0, 0, 0, 1]];
      f.x = motion(f.x, ud); f.P = M.add(M.mul(M.mul(F, f.P), M.T(F)), Qm()); if (fix) Object.assign(f, linUpdate(f.x, f.P, z, R)); }
    // UKF, CKF
    for (const [i, kind] of [[1, "UKF"], [2, "CKF"]]) { const f = S.f[i]; Object.assign(f, sigmaPredict(f.x, f.P, ud, kind)); if (fix) Object.assign(f, linUpdate(f.x, f.P, z, R)); }
    // EnKF: each member gets its own noisy input, then a perturbed observation
    { const f = S.f[3];
      S.ens = S.ens.map((m) => motion(m, [ud[0] + 0.3 * r.normal(), ud[1] + oq * r.normal()]));
      const N = S.ens.length, mean = [0, 0, 0, 0]; S.ens.forEach((m) => m.forEach((v, j) => (mean[j] += v / N)));
      let P = M.zeros(4, 4); S.ens.forEach((m) => { const d = m.map((v, j) => v - mean[j]); P = M.add(P, M.scale(d.map((a) => d.map((b) => a * b)), 1 / (N - 1))); });
      if (fix) { const Sm = M.add(M.mul(M.mul(H, P), M.T(H)), R), K = M.mul(M.mul(P, M.T(H)), M.inv(Sm));
        S.ens = S.ens.map((m) => { const zz = [z[0] + w.p.gps * r.normal() - m[0], z[1] + w.p.gps * r.normal() - m[1]]; return m.map((v, i) => v + K[i][0] * zz[0] + K[i][1] * zz[1]); });
        mean.fill(0); S.ens.forEach((m) => m.forEach((v, j) => (mean[j] += v / N))); }
      f.x = mean; f.P = P; }
    if (fix) S.hz.push(z);
    S.f.forEach((f) => f.h.push(f.x.slice(0, 2))); S.ht.push(S.xt.slice(0, 2)); S.hd.push(S.xd.slice(0, 2)); S.k++;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-14, 14], [-3, 25], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    const cols = [c.line, c.acc, c.green, c.pink];
    S.hz.slice(-40).forEach((z) => KB.dot(ctx, v, z[0], z[1], 2, c.faint));
    KB.path(ctx, v, S.hd, c.amber, 1.2, [2, 3]);
    KB.path(ctx, v, S.ht, c.fg, 1.5, [5, 4]);
    S.f.forEach((f, i) => KB.path(ctx, v, f.h, cols[i], 1.6));
    S.ens.forEach((m) => KB.dot(ctx, v, m[0], m[1], 1.5, c.pink));
    const rms = (h) => { let s = 0; for (let i = 0; i < h.length; i++) s += (h[i][0] - S.ht[i][0]) ** 2 + (h[i][1] - S.ht[i][1]) ** 2; return Math.sqrt(s / Math.max(1, h.length)); };
    w.say(`<b>- -</b> truth &nbsp; <span style="color:${c.amber}">··</span> odometry only (${rms(S.hd).toFixed(2)} m) &nbsp; ` +
      NAMES.map((nm, i) => `<span style="color:${cols[i]}">━</span> ${nm} <b>${rms(S.f[i].h).toFixed(2)} m</b>`).join(" &nbsp; ") +
      `<br>RMS position error, t = ${(S.k * dt).toFixed(1)} s. With sparse fixes and a noisy heading the nonlinearity bites, and the sampling-based filters usually beat the EKF; with frequent fixes they all agree. EnKF accuracy depends on ensemble size (pink dots).`);
  }
  reset();
});

/* η³-spline trajectory (after PythonRobotics PathPlanning/Eta3SplineTrajectory): a path made of η³ segments,
 * driven with a jerk-limited ("S-curve") speed profile from rest to rest: jerk is ±j_max or 0, so acceleration
 * ramps up and down instead of jumping, and speed never exceeds v_max.
 *   accelerate 0 → v: distance s(v) = v (v/a + a/j) / 2  if v ≥ a²/j,  else  v √(v/j)
 *   peak speed v_p = min(v_max, v with 2 s(v) = total length)
 * Usage: <div class="kb-widget" data-widget="eta3-trajectory"></div>
 */
KB.register("eta3-trajectory", (el) => {
  const w = KB.ui(el, {
    height: 320,
    controls: [
      { k: "vmax", label: "Max speed v_max [m/s]", min: 0.5, max: 6, step: 0.1, value: 3 },
      { k: "amax", label: "Max acceleration a_max [m/s²]", min: 0.2, max: 4, step: 0.1, value: 1.5 },
      { k: "jmax", label: "Max jerk j_max [m/s³]", min: 0.2, max: 10, step: 0.1, value: 2 },
      { k: "play", button: "Play" },
    ],
    onChange: () => { build(); play(); }, onButton: () => play(),
  }, null);
  function eta3Coeffs(P0, P1, eta, kappa) {
    let tmp1, tmp2, tmp3, tmp4, tmp5;
        const ca = Math.cos(P0[2])
        const sa = Math.sin(P0[2])
        const cb = Math.cos(P1[2])
        const sb = Math.sin(P1[2])
        const C = [new Array(8).fill(0), new Array(8).fill(0)];
        C[0][0] = P0[0]
        C[1][0] = P0[1]
        C[0][1] = eta[0] * ca
        C[1][1] = eta[0] * sa
        C[0][2] = 1.0 / 2 * eta[2] *  ca - 1.0 / 2 * eta[0]**2 * kappa[0] * sa
        C[1][2] = 1.0 / 2 * eta[2] *  sa + 1.0 / 2 * eta[0]**2 * kappa[0] * ca
        C[0][3] = 1.0 / 6 * eta[4] * ca - 1.0 / 6 *  (eta[0]**3 * kappa[1] + 3.0 * eta[0] * eta[2] * kappa[0]) * sa
        C[1][3] = 1.0 / 6 * eta[4] * sa + 1.0 / 6 *  (eta[0]**3 * kappa[1] + 3.0 * eta[0] * eta[2] * kappa[0]) * ca
        tmp1 = 35.0 * (P1[0] - P0[0])
        tmp2 = (20.0 * eta[0] + 5 * eta[2] + 2.0 / 3 * eta[4]) * ca
        tmp3 = (5.0 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 * kappa[1]
                + 2.0 * eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (15.0 * eta[1] - 5.0 / 2 * eta[3] + 1.0 / 6 * eta[5]) * cb
        tmp5 = (5.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 *
                kappa[3] - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][4] = tmp1 - tmp2 + tmp3 - tmp4 - tmp5
        tmp1 = 35.0 * (P1[1] - P0[1])
        tmp2 = (20.0 * eta[0] + 5.0 * eta[2] + 2.0 / 3 * eta[4]) * sa
        tmp3 = (5.0 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 * kappa[1]
                + 2.0 * eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = (15.0 * eta[1] - 5.0 / 2 * eta[3] + 1.0 / 6 * eta[5]) * sb
        tmp5 = (5.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 *
                kappa[3] - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][4] = tmp1 - tmp2 - tmp3 - tmp4 + tmp5
        tmp1 = -84.0 * (P1[0] - P0[0])
        tmp2 = (45.0 * eta[0] + 10.0 * eta[2] + eta[4]) * ca
        tmp3 = (10.0 * eta[0] ** 2 * kappa[0] + eta[0] ** 3 * kappa[1] + 3.0 *
                eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (39.0 * eta[1] - 7.0 * eta[3] + 1.0 / 2 * eta[5]) * cb
        tmp5 = + (7.0 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 * kappa[3]
                  - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][5] = tmp1 + tmp2 - tmp3 + tmp4 + tmp5
        tmp1 = -84.0 * (P1[1] - P0[1])
        tmp2 = (45.0 * eta[0] + 10.0 * eta[2] + eta[4]) * sa
        tmp3 = (10.0 * eta[0] ** 2 * kappa[0] + eta[0] ** 3 * kappa[1] + 3.0 *
                eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = (39.0 * eta[1] - 7.0 * eta[3] + 1.0 / 2 * eta[5]) * sb
        tmp5 = - (7.0 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 * kappa[3]
                  - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][5] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
        tmp1 = 70.0 * (P1[0] - P0[0])
        tmp2 = (36.0 * eta[0] + 15.0 / 2 * eta[2] + 2.0 / 3 * eta[4]) * ca
        tmp3 = + (15.0 / 2 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 *
                  kappa[1] + 2.0 * eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (34.0 * eta[1] - 13.0 / 2 * eta[3] + 1.0 / 2 * eta[5]) * cb
        tmp5 = - (13.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 *
                  kappa[3] - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][6] = tmp1 - tmp2 + tmp3 - tmp4 + tmp5
        tmp1 = 70.0 * (P1[1] - P0[1])
        tmp2 = - (36.0 * eta[0] + 15.0 / 2 * eta[2] + 2.0 / 3 * eta[4]) * sa
        tmp3 = - (15.0 / 2 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 *
                  kappa[1] + 2.0 * eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = - (34.0 * eta[1] - 13.0 / 2 * eta[3] + 1.0 / 2 * eta[5]) * sb
        tmp5 = + (13.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 *
                  kappa[3] - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][6] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
        tmp1 = -20.0 * (P1[0] - P0[0])
        tmp2 = (10.0 * eta[0] + 2.0 * eta[2] + 1.0 / 6 * eta[4]) * ca
        tmp3 = - (2.0 * eta[0] ** 2 * kappa[0] + 1.0 / 6 * eta[0] ** 3 * kappa[1]
                  + 1.0 / 2 * eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (10.0 * eta[1] - 2.0 * eta[3] + 1.0 / 6 * eta[5]) * cb
        tmp5 = (2.0 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 * kappa[3]
                - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][7] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
        tmp1 = -20.0 * (P1[1] - P0[1])
        tmp2 = (10.0 * eta[0] + 2.0 * eta[2] + 1.0 / 6 * eta[4]) * sa
        tmp3 = (2.0 * eta[0] ** 2 * kappa[0] + 1.0 / 6 * eta[0] ** 3 * kappa[1]
                + 1.0 / 2 * eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = (10.0 * eta[1] - 2.0 * eta[3] + 1.0 / 6 * eta[5]) * sb
        tmp5 = - (2.0 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 * kappa[3]
                  - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][7] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
    return C;
  }
  const ev = (C, u) => C.map((r) => r.reduce((s, c, i) => s + c * u ** i, 0));
  const POSES = [[0, 0, 0], [4, 2, 0.6], [8, 0.5, -0.8], [12, 1.5, 0.4], [15, 3, 1.2]];
  const path = []; // [x, y, s]
  (() => { let s = 0, prev = null;
    for (let k = 0; k + 1 < POSES.length; k++) { const C = eta3Coeffs(POSES[k], POSES[k + 1], [4, 4, 0, 0, 0, 0], [0, 0, 0, 0]);
      for (let i = k ? 1 : 0; i <= 200; i++) { const p = ev(C, i / 200); if (prev) s += Math.hypot(p[0] - prev[0], p[1] - prev[1]); prev = p; path.push([p[0], p[1], s]); } } })();
  const L = path[path.length - 1][2];
  let prof, anim, tNow = 0;

  function build() {
    const { vmax, amax: a, jmax: j } = w.p;
    const sAcc = (v) => (v >= (a * a) / j ? (v * (v / a + a / j)) / 2 : v * Math.sqrt(v / j));
    let vp = vmax; if (2 * sAcc(vp) > L) { let lo = 0, hi = vmax; for (let i = 0; i < 60; i++) { const m = (lo + hi) / 2; if (2 * sAcc(m) > L) hi = m; else lo = m; } vp = lo; }
    const T1 = vp >= (a * a) / j ? a / j : Math.sqrt(vp / j), T2 = vp >= (a * a) / j ? vp / a - a / j : 0, Tc = (L - 2 * sAcc(vp)) / vp;
    const phases = [[j, T1], [0, T2], [-j, T1], [0, Tc], [-j, T1], [0, T2], [j, T1]];
    const out = []; let t = 0, s = 0, v = 0, acc = 0; const dt = 0.005;
    for (const [jj, T] of phases) { const n = Math.max(0, Math.round(T / dt)); for (let i = 0; i < n; i++) { acc += jj * dt; v += acc * dt; s += v * dt; t += dt; out.push([t, s, Math.max(0, v), acc, jj]); } }
    prof = { out, vp, T: t, Tc, reached: vp >= vmax - 1e-6 };
  }
  function play() { if (anim) anim.stop(); tNow = 0; anim = KB.loop(w, (dt) => { tNow += dt; draw(); return tNow < prof.T + 0.5; }); }
  function at(s) { let lo = 0, hi = path.length - 1; while (hi - lo > 1) { const m = (lo + hi) >> 1; if (path[m][2] < s) lo = m; else hi = m; } return path[hi]; }

  function draw() {
    const g = w.frame(), { ctx, c, W, H } = g;
    const split = Math.floor(W * 0.5);
    const v = KB.view({ x: 6, y: 6, w: split - 12, h: H - 12 }, [-1, 16], [-3, 5], true);
    // colour the path by planned speed
    for (let i = 1; i < path.length; i++) {
      const k = prof.out.findIndex((q) => q[1] >= path[i][2]); const sp = k >= 0 ? prof.out[k][2] : 0;
      ctx.strokeStyle = c.line; ctx.globalAlpha = 0.2 + 0.8 * (sp / Math.max(0.1, prof.vp)); ctx.lineWidth = 4;
      ctx.beginPath(); ctx.moveTo(v.X(path[i - 1][0]), v.Y(path[i - 1][1])); ctx.lineTo(v.X(path[i][0]), v.Y(path[i][1])); ctx.stroke();
    }
    ctx.globalAlpha = 1;
    POSES.forEach((p) => KB.pose(ctx, v, p[0], p[1], p[2], c.faint, 9, false));
    const idx = Math.min(prof.out.length - 1, Math.floor(tNow / 0.005)), cur = prof.out[Math.max(0, idx)] || [0, 0, 0, 0, 0];
    const here = at(cur[1]); KB.dot(ctx, v, here[0], here[1], 6, c.red);
    // right: v, a, j against time, stacked
    const rows = [["speed v [m/s]", 2, Math.max(0.5, w.p.vmax) * 1.1, 0], ["accel a [m/s²]", 3, w.p.amax * 1.2, 1], ["jerk j [m/s³]", 4, w.p.jmax * 1.2, 2]];
    const hh = (H - 16) / 3;
    rows.forEach(([lab, col, lim, r]) => {
      const box = { x: split + 40, y: 6 + r * hh, w: W - split - 52, h: hh - 18 };
      const vv = KB.view(box, [0, prof.T], r === 0 ? [0, lim] : [-lim, lim]);
      ctx.strokeStyle = c.grid; ctx.strokeRect(box.x, box.y, box.w, box.h);
      KB.path(ctx, vv, [[0, 0], [prof.T, 0]], c.grid, 1);
      KB.path(ctx, vv, prof.out.filter((_, i) => i % 4 === 0).map((q) => [q[0], q[col]]), [c.line, c.acc, c.green][r], 1.8);
      KB.path(ctx, vv, [[cur[0], vv.yr[0]], [cur[0], vv.yr[1]]], c.red, 1, [3, 3]);
      ctx.fillStyle = c.muted; ctx.fillText(lab, box.x + 4, box.y + 11);
    });
    ctx.fillText(`time → ${prof.T.toFixed(1)} s`, W - 80, H - 2);
    w.say(`Path length ${L.toFixed(1)} m (four η³ segments) · trip time <b>${prof.T.toFixed(1)} s</b> · peak speed ${prof.vp.toFixed(2)} m/s` +
      (prof.reached ? "" : ` (the path is too short to reach v_max with these limits)`) +
      `<br>Jerk only switches between ±j_max and 0, so acceleration ramps smoothly: easier on motors, payloads and passengers. Lower j_max to see longer ramps.`);
  }
  build(); play();
});

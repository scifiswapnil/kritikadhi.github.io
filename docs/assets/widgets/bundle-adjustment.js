/* Bundle adjustment in a flat world. Cameras are 1D pinholes: a point at (x_c, y_c) in the camera frame
 * (x_c forward) lands on the image line at  u = f · y_c / x_c.  Unknowns: the poses of cameras 2..6 and
 * every 2D point; camera 1 is fixed. One camera cannot measure distance, so scale is pinned by a wheel-
 * odometry factor on the position of camera 2. Levenberg-Marquardt minimises the total squared
 * reprojection error  Σ (u_measured − u_predicted)².
 */
KB.register("bundle-adjustment", (el) => {
  const F = 500; // focal length in pixels
  const w = KB.ui(el, {
    height: 480,
    controls: [
      { k: "init", label: "Initial guess error", min: 0, max: 1, step: 0.05, value: 0.5 },
      { k: "pix", label: "Keypoint noise σ [px]", min: 0, max: 5, step: 0.1, value: 1 },
      { k: "odo", check: true, label: "Odometry factor fixes scale", value: true },
      { k: "step", button: "One LM step" },
      { k: "solve", button: "Solve" },
      { k: "reset", button: "Reset" },
    ],
    onChange: () => { reset(); draw(); },
    onButton: (b) => { if (b === "step") lm(); else if (b === "solve") for (let i = 0; i < 30; i++) lm(); else reset(); draw(); },
  }, draw);

  const camT = [0, 1, 2, 3, 4, 5].map((k) => { const x = 1.1 * k - 0.4, y = -0.3 - 0.25 * Math.sin(k); return [x, y, Math.atan2(3.2 - y, 4 - x)]; });
  let ptT, obs, X, lambda, it, cost0;
  const nC = camT.length;
  function project(cam, p) {
    const c = Math.cos(cam[2]), s = Math.sin(cam[2]), dx = p[0] - cam[0], dy = p[1] - cam[1];
    const xc = c * dx + s * dy, yc = -s * dx + c * dy;
    return xc > 0.05 ? F * yc / xc : null;
  }
  // Parameter vector: cams 1..3 (x, y, θ), then points (x, y).
  const NP = 3 * (camT.length - 1);
  const unpack = (v) => ({ cams: [camT[0]].concat(camT.slice(1).map((_, k) => v.slice(3 * k, 3 * k + 3))), pts: ptT.map((_, j) => v.slice(NP + 2 * j, NP + 2 + 2 * j)) });

  function reset() {
    const r = KB.rng(21);
    ptT = []; for (let j = 0; j < 14; j++) ptT.push([2 + 4 * r(), 1.5 + 3.5 * r()]);
    obs = [];
    camT.forEach((cam, i) => ptT.forEach((p, j) => { const u = project(cam, p); if (u !== null && Math.abs(u) < 860) obs.push({ i, j, u: u + w.p.pix * r.normal() }); }));
    const e = w.p.init;
    X = [];
    for (let k = 1; k < nC; k++) X.push(camT[k][0] + 0.5 * e * r.normal(), camT[k][1] + 0.5 * e * r.normal(), camT[k][2] + 0.15 * e * r.normal());
    ptT.forEach((p) => X.push(p[0] + 0.8 * e * r.normal(), p[1] + 0.8 * e * r.normal()));
    lambda = 1e-2; it = 0; cost0 = cost(X);
  }
  function residuals(v) {
    const { cams, pts } = unpack(v), res = [];
    obs.forEach((o) => { const u = project(cams[o.i], pts[o.j]); res.push(u === null ? 200 : u - o.u); });
    if (w.p.odo) { res.push((cams[1][0] - camT[1][0]) * 400); res.push((cams[1][1] - camT[1][1]) * 400); } // σ = 2.5 mm, in pixel units
    return res;
  }
  const cost = (v) => residuals(v).reduce((a, r) => a + r * r, 0);
  function lm() {
    const n = X.length, r0 = residuals(X), m = r0.length, J = KB.M.zeros(m, n), h = 1e-6;
    for (let k = 0; k < n; k++) { const v = X.slice(); v[k] += h; const r1 = residuals(v); for (let i = 0; i < m; i++) J[i][k] = (r1[i] - r0[i]) / h; }
    const H = KB.M.zeros(n, n), g = new Array(n).fill(0);
    for (let i = 0; i < m; i++) for (let a = 0; a < n; a++) { const Ja = J[i][a]; if (!Ja) continue; g[a] += Ja * r0[i]; for (let b = 0; b < n; b++) H[a][b] += Ja * J[i][b]; }
    const c0 = r0.reduce((a, r) => a + r * r, 0);
    for (let tries = 0; tries < 8; tries++) {
      const Hd = H.map((row, a) => row.map((x, b) => (a === b ? x * (1 + lambda) + 1e-9 : x)));
      const dx = KB.M.flat(KB.M.mul(KB.M.inv(Hd), KB.M.col(g.map((x) => -x))));
      const Xn = X.map((x, k) => x + dx[k]);
      if (cost(Xn) < c0) { X = Xn; lambda = Math.max(1e-7, lambda / 3); it++; return; }
      lambda *= 4;
    }
    it++;
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const { cams, pts } = unpack(X);
    const gh = 300, v = KB.axes({ ctx, W, H: gh, c }, [-1, 6.6], [-1, 5.5], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    const camCol = [c.fg, c.line, c.acc, c.pink, c.amber, c.green];
    // Measured rays (from each estimated camera along its measured pixel) and the error to the estimated point.
    obs.forEach((o) => {
      const cam = cams[o.i], ang = cam[2] + Math.atan2(o.u, F), p = pts[o.j];
      const dist = Math.hypot(p[0] - cam[0], p[1] - cam[1]);
      ctx.globalAlpha = 0.25; KB.path(ctx, v, [[cam[0], cam[1]], [cam[0] + dist * Math.cos(ang), cam[1] + dist * Math.sin(ang)]], camCol[o.i], 1); ctx.globalAlpha = 1;
      const u = project(cam, p), e = u === null ? 50 : Math.abs(u - o.u);
      if (e > 2) KB.path(ctx, v, [[cam[0] + dist * Math.cos(ang), cam[1] + dist * Math.sin(ang)], p], c.red, Math.min(3, 0.6 + e / 20));
    });
    ptT.forEach((p) => KB.dot(ctx, v, p[0], p[1], 4, c.faint, true));
    pts.forEach((p) => KB.dot(ctx, v, p[0], p[1], 3.2, c.green));
    camT.forEach((cam) => KB.pose(ctx, v, cam[0], cam[1], cam[2], c.faint, 11, false));
    cams.forEach((cam, i) => { KB.pose(ctx, v, cam[0], cam[1], cam[2], camCol[i], 11); KB.label(ctx, v, cam[0], cam[1], "C" + (i + 1), camCol[i], -6, 18); });
    // Image strips: measured (|) vs predicted (●) pixel of every keypoint.
    const sy = gh + 14, rowH = (H - sy - 6) / nC, x0 = 60, x1 = W - 16, U = (u) => x0 + ((u + 900) / 1800) * (x1 - x0);
    for (let i = 0; i < nC; i++) {
      const y = sy + i * rowH + rowH / 2;
      ctx.strokeStyle = c.grid; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(x0, y); ctx.lineTo(x1, y); ctx.stroke();
      ctx.fillStyle = camCol[i]; ctx.fillText(`C${i + 1} image`, 6, y + 4);
      obs.filter((o) => o.i === i).forEach((o) => {
        const u = project(cams[i], pts[o.j]);
        ctx.strokeStyle = camCol[i]; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(U(o.u), y - 6); ctx.lineTo(U(o.u), y + 6); ctx.stroke();
        if (u !== null) { ctx.strokeStyle = c.red; ctx.lineWidth = 1; ctx.beginPath(); ctx.moveTo(U(o.u), y); ctx.lineTo(U(u), y); ctx.stroke(); ctx.beginPath(); ctx.arc(U(u), y, 2.5, 0, 2 * Math.PI); ctx.fillStyle = c.red; ctx.fill(); }
      });
    }
    const res = residuals(X).slice(0, obs.length), rms = Math.sqrt(res.reduce((a, r) => a + r * r, 0) / res.length);
    const pe = Math.sqrt(pts.reduce((a, p, j) => a + (p[0] - ptT[j][0]) ** 2 + (p[1] - ptT[j][1]) ** 2, 0) / pts.length);
    w.say(`<span style="color:${c.green}">●</span> estimated points &nbsp;<span style="color:${c.faint}">◯ ▷</span> truth &nbsp;thin rays = measured directions &nbsp;<span style="color:${c.red}">━</span> reprojection error<br>` +
      `${obs.length} observations · LM iterations ${it} · RMS reprojection error <b>${rms.toFixed(2)} px</b> · point error ${(100 * pe).toFixed(1)} cm` +
      (w.p.odo ? "" : ` · <b>no scale anchor:</b> the map can shrink or grow and still fit every pixel`));
  }
  reset();
});

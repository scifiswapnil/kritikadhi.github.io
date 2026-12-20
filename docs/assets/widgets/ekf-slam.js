/* EKF SLAM (after PythonRobotics SLAM/EKFSLAM). One big state holds the robot pose and every landmark:
 *   x = [x, y, θ, m1x, m1y, m2x, m2y, ...]
 * Driving grows the robot's uncertainty; seeing a landmark again shrinks both the robot's and the map's,
 * because the covariance P links them. Landmarks are identified by id here (known data association).
 */
KB.register("ekf-slam", (el) => {
  const { M } = KB, dt = 0.1;
  const LM = [[10, -2], [15, 10], [3, 15], [-5, 20], [-10, 8], [-3, 2], [6, 6], [12, 22]];
  const w = KB.ui(el, {
    height: 360,
    controls: [
      { k: "range", label: "Sensor range [m]", min: 3, max: 25, step: 0.5, value: 10 },
      { k: "rn", label: "Range noise σ [m]", min: 0.05, max: 1.5, step: 0.05, value: 0.2 },
      { k: "odo", label: "Odometry noise (yaw rate σ) [deg/s]", min: 1, max: 30, step: 1, value: 8 },
      { k: "reset", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  let S, anim;
  function reset() {
    S = { r: KB.rng(13), k: 0, xt: [0, 0, 0], xd: [0, 0, 0], x: [0, 0, 0], P: M.zeros(3, 3), ids: [], ht: [], hd: [], he: [], seen: [] };
    if (!anim || !anim.running) anim = KB.loop(w, () => { step(); draw(); return S.k < 900; });
  }
  const mv = (x, v, om) => [x[0] + v * Math.cos(x[2]) * dt, x[1] + v * Math.sin(x[2]) * dt, KB.wrap(x[2] + om * dt)];
  function step() {
    const { r } = S, v = 1.2, om = 0.1, bs = 2 * Math.PI / 180, os = w.p.odo * Math.PI / 180;
    S.xt = mv(S.xt, v, om);
    const vd = v + 0.1 * r.normal(), od = om + os * r.normal();
    S.xd = mv(S.xd, vd, od);
    // predict: only the robot part of the state moves
    const n = S.x.length, th = S.x[2];
    const r3 = mv(S.x, vd, od); S.x[0] = r3[0]; S.x[1] = r3[1]; S.x[2] = r3[2];
    const G = M.eye(n); G[0][2] = -vd * Math.sin(th) * dt; G[1][2] = vd * Math.cos(th) * dt;
    S.P = M.mul(M.mul(G, S.P), M.T(G));
    S.P[0][0] += (0.1 * dt) ** 2; S.P[1][1] += (0.1 * dt) ** 2; S.P[2][2] += (os * dt) ** 2;
    S.seen = [];
    LM.forEach((l, id) => {
      const dx = l[0] - S.xt[0], dy = l[1] - S.xt[1], d = Math.hypot(dx, dy);
      if (d > w.p.range) return;
      const z = [d + w.p.rn * r.normal(), KB.wrap(Math.atan2(dy, dx) - S.xt[2] + bs * r.normal())];
      S.seen.push(id);
      let j = S.ids.indexOf(id);
      if (j < 0) {   // new landmark: append to the state with a huge covariance
        S.ids.push(id); j = S.ids.length - 1;
        S.x.push(S.x[0] + z[0] * Math.cos(S.x[2] + z[1]), S.x[1] + z[0] * Math.sin(S.x[2] + z[1]));
        const m = S.x.length, P2 = M.zeros(m, m);
        for (let a = 0; a < m - 2; a++) for (let b = 0; b < m - 2; b++) P2[a][b] = S.P[a][b];
        P2[m - 2][m - 2] = P2[m - 1][m - 1] = 1e3; S.P = P2;
      }
      const m = S.x.length, ix = 3 + 2 * j;
      const ex = S.x[ix] - S.x[0], ey = S.x[ix + 1] - S.x[1], q = ex * ex + ey * ey, sq = Math.sqrt(q);
      const zh = [sq, KB.wrap(Math.atan2(ey, ex) - S.x[2])];
      const H = M.zeros(2, m);
      H[0][0] = -ex / sq; H[0][1] = -ey / sq; H[1][0] = ey / q; H[1][1] = -ex / q; H[1][2] = -1;
      H[0][ix] = ex / sq; H[0][ix + 1] = ey / sq; H[1][ix] = -ey / q; H[1][ix + 1] = ex / q;
      const Sm = M.add(M.mul(M.mul(H, S.P), M.T(H)), [[w.p.rn ** 2, 0], [0, bs ** 2]]);
      const K = M.mul(M.mul(S.P, M.T(H)), M.inv(Sm)), y = [z[0] - zh[0], KB.wrap(z[1] - zh[1])];
      S.x = S.x.map((a, i) => a + K[i][0] * y[0] + K[i][1] * y[1]); S.x[2] = KB.wrap(S.x[2]);
      S.P = M.mul(M.sub(M.eye(m), M.mul(K, H)), S.P);
    });
    S.ht.push(S.xt.slice(0, 2)); S.hd.push(S.xd.slice(0, 2)); S.he.push(S.x.slice(0, 2)); S.k++;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-16, 20], [-6, 26], { equal: true, xlabel: "x [m]", ylabel: "y [m]" });
    LM.forEach((l, id) => {
      if (S.seen.includes(id)) KB.path(ctx, v, [S.xt.slice(0, 2), l], c.grid, 1);
      ctx.fillStyle = c.fg; ctx.fillRect(v.X(l[0]) - 3.5, v.Y(l[1]) - 3.5, 7, 7);
    });
    S.ids.forEach((id, j) => {
      const ix = 3 + 2 * j, P = [[S.P[ix][ix], S.P[ix][ix + 1]], [S.P[ix + 1][ix], S.P[ix + 1][ix + 1]]];
      KB.ellipse(ctx, v, S.x[ix], S.x[ix + 1], P, c.green, 2, 0.12);
      KB.dot(ctx, v, S.x[ix], S.x[ix + 1], 2.5, c.green);
    });
    KB.path(ctx, v, S.ht, c.fg, 1.5, [5, 4]);
    KB.path(ctx, v, S.hd, c.amber, 1.5);
    KB.path(ctx, v, S.he, c.line, 2.2);
    KB.ellipse(ctx, v, S.x[0], S.x[1], S.P, c.acc, 2, 0.15);
    KB.pose(ctx, v, S.x[0], S.x[1], S.x[2], c.line, 10);
    const err = Math.hypot(S.x[0] - S.xt[0], S.x[1] - S.xt[1]), derr = Math.hypot(S.xd[0] - S.xt[0], S.xd[1] - S.xt[1]);
    w.say(`■ true landmarks &nbsp; <span style="color:${c.green}">◯</span> mapped landmarks (2σ) &nbsp; <b>- -</b> truth &nbsp; ` +
      `<span style="color:${c.amber}">━</span> odometry only &nbsp; <span style="color:${c.line}">━</span> EKF SLAM<br>` +
      `t = ${(S.k * dt).toFixed(1)} s · state size ${S.x.length} · robot error: SLAM ${err.toFixed(2)} m, odometry ${derr.toFixed(2)} m`);
  }
  reset();
});

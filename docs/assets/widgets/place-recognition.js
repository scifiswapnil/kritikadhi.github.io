/* Loop-closure detection by place recognition. At every pose the robot summarises what it sees as a
 * rotation-invariant descriptor: the sorted distances to the nearest landmarks within sensor range (a toy
 * version of lidar ring descriptors such as Scan Context). Each new descriptor is compared with all older
 * ones; the best match above a threshold becomes a loop-closure candidate. Repeated structure fools the
 * descriptor (perceptual aliasing); an odometry gate rejects candidates the robot could not have reached.
 */
KB.register("place-recognition", (el) => {
  const w = KB.ui(el, {
    height: 420,
    controls: [
      { k: "th", label: "Similarity threshold", min: 0.5, max: 0.99, step: 0.01, value: 0.8 },
      { k: "range", label: "Sensor range [m]", min: 2, max: 6, step: 0.5, value: 4 },
      { k: "alias", check: true, label: "Second room is a copy of the first", value: true },
      { k: "gate", check: true, label: "Odometry gate (geometric check)", value: false },
    ],
  }, draw);
  const SHIFT = 14;

  function world() {
    const r = KB.rng(4), A = [];
    for (let i = 0; i < 26; i++) A.push([-2 + 10 * r(), -2 + 9 * r()]);
    const Bm = w.p.alias ? A.map(([x, y]) => [x + SHIFT, y]) : Array.from({ length: 26 }, () => [-2 + SHIFT + 10 * r(), -2 + 9 * r()]);
    const corr = Array.from({ length: 6 }, () => [8.5 + 3 * r(), -1.5 + 2.5 * r()]);
    return A.concat(Bm, corr);
  }
  function path() {
    const wp = [[0, 0], [6, 0], [6, 5], [0, 5], [0, 0], [6, 0], [14, 0], [20, 0], [20, 5], [14, 5], [14, 0], [6, 0], [6, 5], [0, 5]];
    const P = [];
    for (let k = 0; k + 1 < wp.length; k++) {
      const [a, b] = [wp[k], wp[k + 1]], L = Math.hypot(b[0] - a[0], b[1] - a[1]), n = Math.round(L / 0.5);
      for (let i = 0; i < n; i++) P.push([a[0] + (b[0] - a[0]) * i / n, a[1] + (b[1] - a[1]) * i / n, Math.atan2(b[1] - a[1], b[0] - a[0])]);
    }
    return P;
  }
  // Descriptor: the K smallest landmark distances, sorted (rotation-invariant), padded with the range.
  const K = 8;
  function descriptor(p, lms, R) {
    const d = lms.map(([x, y]) => Math.hypot(x - p[0], y - p[1])).filter((v) => v < R).sort((a, b) => a - b);
    while (d.length < K) d.push(R);
    return d.slice(0, K);
  }
  const cos = (a, b) => Math.exp(-a.reduce((s, v, i) => s + (v - b[i]) ** 2, 0) / (K * 0.25 ** 2));

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const L = world(), P = path(), N = P.length, R = w.p.range;
    // Odometry estimate with heading drift, used for the gate.
    const r = KB.rng(9), O = [[0, 0]]; let th = 0, dist = [0];
    for (let i = 1; i < N; i++) {
      const d = Math.hypot(P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1]); th += KB.wrap(P[i][2] - P[i - 1][2]) + 0.01 * r.normal();
      O.push([O[i - 1][0] + d * Math.cos(th), O[i - 1][1] + d * Math.sin(th)]); dist.push(dist[i - 1] + d);
    }
    const D = P.map((p) => descriptor(p, L, R));
    const S = []; for (let i = 0; i < N; i++) { S.push(new Float32Array(N)); for (let j = 0; j < i; j++) S[i][j] = cos(D[i], D[j]); }
    const GAP = 16, found = [];
    let tp = 0, fp = 0, possible = 0, hit = 0;
    for (let i = GAP; i < N; i++) {
      let best = -1, bj = -1;
      for (let j = 0; j < i - GAP; j++) {
        if (w.p.gate) { const drift = 1 + 0.08 * (dist[i] - dist[j]) ** 0.5 * 3; if (Math.hypot(O[i][0] - O[j][0], O[i][1] - O[j][1]) > drift) continue; }
        if (S[i][j] > best) { best = S[i][j]; bj = j; }
      }
      const canLoop = P.slice(0, i - GAP).some((q) => Math.hypot(q[0] - P[i][0], q[1] - P[i][1]) < 1.0);
      if (canLoop) possible++;
      if (bj >= 0 && best >= w.p.th) {
        const ok = Math.hypot(P[bj][0] - P[i][0], P[bj][1] - P[i][1]) < 1.5;
        found.push({ i, j: bj, ok }); if (ok) { tp++; if (canLoop) hit++; } else fp++;
      }
    }
    // Map
    const narrow = W < 600, mapW = narrow ? W : W - 200, mapH = narrow ? H - 170 : H;
    const v = KB.axes({ ctx, W: mapW, H: mapH, c }, [-3, 22], [-3, 8], { equal: true, width: mapW, xlabel: "x [m]", ylabel: "y [m]" });
    if (w.p.alias) { ctx.fillStyle = c.amber; ctx.globalAlpha = 0.08; ctx.fillRect(v.X(-2), v.Y(7), 10 * v.s, 9 * v.s); ctx.fillRect(v.X(-2 + SHIFT), v.Y(7), 10 * v.s, 9 * v.s); ctx.globalAlpha = 1; }
    L.forEach(([x, y]) => KB.dot(ctx, v, x, y, 2.5, c.acc));
    KB.path(ctx, v, P, c.fg, 1.2, [4, 3]);
    found.forEach((f) => { if (f.ok) KB.dot(ctx, v, P[f.i][0], P[f.i][1], 5, c.green, true); else KB.path(ctx, v, [P[f.i], P[f.j]], c.red, 2); });
    KB.pose(ctx, v, P[N - 1][0], P[N - 1][1], P[N - 1][2], c.fg, 9);
    // Similarity matrix
    const sz = narrow ? Math.min(150, W - 60) : 170, ox = narrow ? 40 : W - sz - 14, oy = narrow ? H - sz - 10 : 20, cs = sz / N;
    ctx.fillStyle = c.muted; ctx.fillText("similarity: pose i (down) vs older pose j", ox - (narrow ? 0 : 20), oy - 6);
    for (let i = 0; i < N; i++) for (let j = 0; j < i; j++) {
      const s = S[i][j]; if (s < 0.4) continue;
      ctx.fillStyle = c.line; ctx.globalAlpha = Math.min(1, (s - 0.4) / 0.6) ** 2; ctx.fillRect(ox + j * cs, oy + i * cs, cs + 0.4, cs + 0.4);
    }
    ctx.globalAlpha = 1; ctx.strokeStyle = c.grid; ctx.strokeRect(ox, oy, sz, sz);
    found.forEach((f) => { ctx.fillStyle = f.ok ? c.green : c.red; ctx.fillRect(ox + f.j * cs - 1.5, oy + f.i * cs - 1.5, 3, 3); });
    w.say(`<span style="color:${c.acc}">●</span> landmarks &nbsp;<b>- -</b> path (room A, room B, back to A) &nbsp;<span style="color:${c.green}">◯</span> correct loop closure &nbsp;<span style="color:${c.red}">━</span> false loop closure<br>` +
      `${tp} correct, <b>${fp} false</b> · recall ${possible ? Math.round(100 * hit / possible) : 0} % of the ${possible} poses that revisit a place`);
  }
});

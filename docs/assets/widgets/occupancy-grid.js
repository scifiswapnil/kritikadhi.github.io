/* Occupancy grid mapping with log-odds (after PythonRobotics Mapping/lidar_to_grid_map and ray_casting_grid_map).
 * Each lidar beam lowers the log-odds of the cells it passes through and raises it in the cell where it hits:
 *   l(m) ← l(m) + l_hit  or  l(m) + l_free,     p(m) = 1 − 1 / (1 + e^{l(m)})
 * Optional: distance map (after Mapping/DistanceMap), the distance from every cell to the nearest obstacle.
 */
KB.register("occupancy-grid", (el) => {
  const RES = 0.25, X0 = -10, Y0 = -7, NX = 80, NY = 56;
  const WALLS = [[[-9, -6], [9, -6]], [[9, -6], [9, 6]], [[9, 6], [-9, 6]], [[-9, 6], [-9, -6]],
    [[-3, -6], [-3, 0]], [[3, 6], [3, 1]], [[3, 1], [6, 1]], [[-7, 3], [-5, 3]], [[-5, 3], [-5, 4.5]], [[5, -3.5], [6.5, -2]]];
  const ROUTE = [[-6, -4], [0, -4], [6, -4], [7, 3], [0, 3], [-1, -2], [-6, 0], [-7, -4]];
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "hit", label: "l_hit (evidence for occupied)", min: 0.1, max: 3, step: 0.1, value: 0.9 },
      { k: "free", label: "l_free (evidence for free)", min: 0.05, max: 2, step: 0.05, value: 0.4 },
      { k: "beams", label: "Beams per scan", min: 8, max: 360, step: 4, value: 90 },
      { k: "noise", label: "Range noise σ [m]", min: 0, max: 0.5, step: 0.01, value: 0.05 },
      { k: "dist", check: true, label: "Show distance map", value: false },
      { k: "reset", button: "Restart" },
    ],
    onChange: (k) => (k === "dist" ? draw() : reset()), onButton: () => reset(),
  }, null);
  let S, anim;
  function reset() {
    S = { L: new Float32Array(NX * NY), s: 0, pose: ROUTE[0].slice(), r: KB.rng(2), scan: [] };
    if (!anim || !anim.running) anim = KB.loop(w, () => { step(); draw(); return S.s < ROUTE.length * 60; });
  }
  function rayHit(ox, oy, a) {
    let best = 12;
    const dx = Math.cos(a), dy = Math.sin(a);
    WALLS.forEach(([p, q]) => {
      const ex = q[0] - p[0], ey = q[1] - p[1], den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-9) return;
      const t = ((p[0] - ox) * ey - (p[1] - oy) * ex) / den, u = ((p[0] - ox) * dy - (p[1] - oy) * dx) / den;
      if (t > 0 && u >= 0 && u <= 1 && t < best) best = t;
    });
    return best;
  }
  const cell = (x, y) => { const i = Math.floor((x - X0) / RES), j = Math.floor((y - Y0) / RES); return i >= 0 && j >= 0 && i < NX && j < NY ? j * NX + i : -1; };
  function step() {
    const seg = Math.floor(S.s / 60), f = (S.s % 60) / 60, a = ROUTE[seg % ROUTE.length], b = ROUTE[(seg + 1) % ROUTE.length];
    S.pose = [a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f];
    S.scan = [];
    for (let k = 0; k < w.p.beams; k++) {
      const ang = (2 * Math.PI * k) / w.p.beams, d = rayHit(S.pose[0], S.pose[1], ang);
      const dm = d + w.p.noise * S.r.normal(), hit = d < 12;
      S.scan.push([ang, dm, hit]);
      const seen = new Set();
      for (let t = 0; t < dm - RES * 0.5; t += RES * 0.5) {
        const c = cell(S.pose[0] + t * Math.cos(ang), S.pose[1] + t * Math.sin(ang));
        if (c >= 0 && !seen.has(c)) { seen.add(c); S.L[c] = Math.max(-6, S.L[c] - w.p.free); }
      }
      if (hit) { const c = cell(S.pose[0] + dm * Math.cos(ang), S.pose[1] + dm * Math.sin(ang)); if (c >= 0) S.L[c] = Math.min(6, S.L[c] + w.p.hit); }
    }
    S.s++;
  }
  function distanceMap() {
    const D = new Float32Array(NX * NY).fill(1e9), q = [];
    for (let c = 0; c < NX * NY; c++) if (S.L[c] > 0.6) { D[c] = 0; q.push(c); }
    // two-pass chamfer distance transform (3-4 weights approximate Euclidean)
    const at = (i, j) => (i < 0 || j < 0 || i >= NX || j >= NY ? 1e9 : D[j * NX + i]);
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) { const c = j * NX + i; D[c] = Math.min(D[c], at(i - 1, j) + 1, at(i, j - 1) + 1, at(i - 1, j - 1) + 1.414, at(i + 1, j - 1) + 1.414); }
    for (let j = NY - 1; j >= 0; j--) for (let i = NX - 1; i >= 0; i--) { const c = j * NX + i; D[c] = Math.min(D[c], at(i + 1, j) + 1, at(i, j + 1) + 1, at(i + 1, j + 1) + 1.414, at(i - 1, j + 1) + 1.414); }
    return D;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.view({ x: 10, y: 8, w: g.W - 20, h: g.H - 16 }, [X0, X0 + NX * RES], [Y0, Y0 + NY * RES], true);
    const D = w.p.dist ? distanceMap() : null;
    const dark = KB.css("--kb-card").toLowerCase() !== "#ffffff";
    const cs = RES * v.s;
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) {
      const l = S.L[j * NX + i], p = 1 - 1 / (1 + Math.exp(l));
      let fill;
      if (D) { const d = Math.min(1, (D[j * NX + i] * RES) / 4); fill = `hsl(${190 - 190 * (1 - d)}, 80%, ${dark ? 25 + 30 * d : 85 - 35 * (1 - d)}%)`; }
      else { const shade = dark ? Math.round(25 + (1 - p) * 140) : Math.round(255 - p * 230); fill = `rgb(${shade},${shade},${shade})`; }
      ctx.fillStyle = fill; ctx.fillRect(v.X(X0 + i * RES), v.Y(Y0 + (j + 1) * RES), cs + 0.6, cs + 0.6);
    }
    ctx.globalAlpha = 0.35;
    S.scan.forEach(([a, d]) => KB.path(ctx, v, [S.pose, [S.pose[0] + d * Math.cos(a), S.pose[1] + d * Math.sin(a)]], c.line, 1));
    ctx.globalAlpha = 1;
    S.scan.forEach(([a, d, h]) => h && KB.dot(ctx, v, S.pose[0] + d * Math.cos(a), S.pose[1] + d * Math.sin(a), 1.8, c.red));
    KB.dot(ctx, v, S.pose[0], S.pose[1], 5, c.acc);
    const known = S.L.reduce((a, l) => a + (Math.abs(l) > 0.5 ? 1 : 0), 0);
    w.say(`${D ? "colour = distance to nearest obstacle (blue far, red close)" : "dark = occupied, light = free, grey = unknown"} · ` +
      `<span style="color:${c.red}">●</span> beam hits · mapped ${((100 * known) / (NX * NY)).toFixed(0)} % of cells`);
  }
  reset();
});

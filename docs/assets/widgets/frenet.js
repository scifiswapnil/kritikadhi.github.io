/* Frenet optimal trajectory (after PythonRobotics PathPlanning/FrenetOptimalTrajectory).
 * Work in road coordinates: s along the lane centre, d sideways. Each cycle, sample end offsets d_T and
 * durations T, build a quintic d(t) and a quartic s(t) (speed keeping), throw away candidates that hit an
 * obstacle, and keep the cheapest:
 *   J = k_j ∫ jerk² dt + k_t T + k_d d_T² + k_v (v_target − ṡ(T))²
 */
KB.register("frenet", (el) => {
  const ROADW = 3.5, DT = 0.2;
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "vt", label: "Target speed [m/s]", min: 2, max: 20, step: 0.5, value: 10 },
      { k: "kd", label: "Lateral offset cost k_d", min: 0, max: 5, step: 0.1, value: 1 },
      { k: "kj", label: "Jerk cost k_j", min: 0, max: 1, step: 0.01, value: 0.1 },
      { k: "go", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  // reference line: a gentle S-curve, sampled with arc length
  const REF = []; { let s = 0, prev = null; for (let x = 0; x <= 220; x += 0.5) { const p = [x, 6 * Math.sin(x / 35)]; if (prev) s += Math.hypot(p[0] - prev[0], p[1] - prev[1]); REF.push({ p, s }); prev = p; } }
  const OBS = [[30, 0.2], [55, -2.4], [63, 2.5], [90, 0.8], [120, -1.2], [128, 2.5], [160, -2.2], [168, 1.2]];
  function toXY(s, d) {
    let i = REF.findIndex((r) => r.s >= s); if (i <= 0) i = 1; if (i < 0) i = REF.length - 1;
    const a = REF[i - 1], b = REF[i], t = (s - a.s) / (b.s - a.s || 1), dx = b.p[0] - a.p[0], dy = b.p[1] - a.p[1], L = Math.hypot(dx, dy);
    return [a.p[0] + dx * t - (dy / L) * d, a.p[1] + dy * t + (dx / L) * d];
  }
  const OBXY = OBS.map(([s, d]) => toXY(s, d));
  function quintic(x0, v0, a0, x1, v1, a1, T) {
    const A = [[T ** 3, T ** 4, T ** 5], [3 * T ** 2, 4 * T ** 3, 5 * T ** 4], [6 * T, 12 * T ** 2, 20 * T ** 3]];
    const b = [x1 - x0 - v0 * T - 0.5 * a0 * T * T, v1 - v0 - a0 * T, a1 - a0], s = KB.M.flat(KB.M.mul(KB.M.inv(A), KB.M.col(b)));
    const c = [x0, v0, a0 / 2, ...s];
    return { p: (t) => c[0] + c[1] * t + c[2] * t * t + c[3] * t ** 3 + c[4] * t ** 4 + c[5] * t ** 5, v: (t) => c[1] + 2 * c[2] * t + 3 * c[3] * t * t + 4 * c[4] * t ** 3 + 5 * c[5] * t ** 4,
      a: (t) => 2 * c[2] + 6 * c[3] * t + 12 * c[4] * t * t + 20 * c[5] * t ** 3, j: (t) => 6 * c[3] + 24 * c[4] * t + 60 * c[5] * t * t };
  }
  function quartic(x0, v0, a0, v1, a1, T) {   // speed keeping: end velocity and acceleration fixed, position free
    const A = [[3 * T ** 2, 4 * T ** 3], [6 * T, 12 * T ** 2]], b = [v1 - v0 - a0 * T, a1 - a0], s = KB.M.flat(KB.M.mul(KB.M.inv(A), KB.M.col(b)));
    const c = [x0, v0, a0 / 2, s[0], s[1]];
    return { p: (t) => c[0] + c[1] * t + c[2] * t * t + c[3] * t ** 3 + c[4] * t ** 4, v: (t) => c[1] + 2 * c[2] * t + 3 * c[3] * t * t + 4 * c[4] * t ** 3,
      a: (t) => 2 * c[2] + 6 * c[3] * t + 12 * c[4] * t * t, j: (t) => 6 * c[3] + 24 * c[4] * t };
  }
  let S, anim;
  function reset() { S = { s: 0, sv: 5, sa: 0, d: 0, dv: 0, da: 0, trail: [], cands: [], best: null, k: 0 };
    let acc = 0;
    if (!anim || !anim.running) anim = KB.loop(w, (dt) => { acc += dt; if (acc < 0.06) return true; acc = 0; step(); draw(); return S.s < 190 && S.k < 2000; }); }
  function step() {
    S.cands = []; let best = null;
    for (let dT = -ROADW + 0.75; dT <= ROADW - 0.75 + 1e-9; dT += 0.75) for (let T = 3; T <= 5 + 1e-9; T += 1) for (const vf of [w.p.vt, 0.6 * w.p.vt, 0.3 * w.p.vt]) {
      const lat = quintic(S.d, S.dv, S.da, dT, 0, 0, T), lon = quartic(S.s, S.sv, S.sa, vf, 0, T);
      const pts = []; let jd = 0, js = 0, ok = true, amax = 0;
      for (let t = 0; t <= T + 1e-9; t += DT) {
        const s = lon.p(t), d = lat.p(t), xy = toXY(s, d); pts.push(xy); jd += lat.j(t) ** 2 * DT; js += lon.j(t) ** 2 * DT; amax = Math.max(amax, Math.abs(lon.a(t)));
        if (OBXY.some((o) => Math.hypot(o[0] - xy[0], o[1] - xy[1]) < 2.0)) ok = false;
      }
      if (amax > 4) ok = false;
      const J = ok ? w.p.kj * (jd + js) + 0.1 * T + w.p.kd * dT * dT + 1.0 * (w.p.vt - lon.v(T)) ** 2 : Infinity;
      const cd = { pts, ok, J, lat, lon }; if (vf === w.p.vt || ok) S.cands.push(cd); if (ok && (!best || J < best.J)) best = cd;
    }
    S.best = best;
    if (!best) { S.sv = Math.max(0, S.sv - 4 * DT); S.s += S.sv * DT; S.k++; return; }   // nothing safe: brake
    const t = DT;
    S.s = best.lon.p(t); S.sv = best.lon.v(t); S.sa = best.lon.a(t); S.d = best.lat.p(t); S.dv = best.lat.v(t); S.da = best.lat.a(t);
    S.trail.push(toXY(S.s, S.d)); S.k++;
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const me = toXY(S.s, S.d), span = 60;
    const v = KB.view({ x: 4, y: 4, w: g.W - 8, h: g.H - 8 }, [me[0] - span * 0.3, me[0] + span * 0.7], [me[1] - 14, me[1] + 14], true);
    const edge = (d) => { const p = []; for (let s = Math.max(0, S.s - 40); s < S.s + 80; s += 1) p.push(toXY(s, d)); return p; };
    ctx.fillStyle = c.grid; ctx.beginPath(); const L = edge(ROADW), R = edge(-ROADW).reverse();
    [...L, ...R].forEach((p, i) => (i ? ctx.lineTo(v.X(p[0]), v.Y(p[1])) : ctx.moveTo(v.X(p[0]), v.Y(p[1])))); ctx.fill();
    KB.path(ctx, v, L, c.faint, 2); KB.path(ctx, v, edge(-ROADW), c.faint, 2); KB.path(ctx, v, edge(0), c.faint, 1, [8, 8]);
    S.cands.forEach((cd) => KB.path(ctx, v, cd.pts, cd.ok ? "rgba(124,58,237,.3)" : "rgba(239,68,68,.25)", 1));
    if (S.best) KB.path(ctx, v, S.best.pts, c.green, 3);
    KB.path(ctx, v, S.trail, c.line, 2);
    OBXY.forEach((o) => { ctx.fillStyle = c.red; ctx.beginPath(); ctx.arc(v.X(o[0]), v.Y(o[1]), 1.0 * v.s, 0, 2 * Math.PI); ctx.fill(); });
    const nx = toXY(S.s + 1, S.d); KB.pose(ctx, v, me[0], me[1], Math.atan2(nx[1] - me[1], nx[0] - me[0]), c.line, 12);
    w.say(`<span style="color:#7c3aed">━</span> safe candidates &nbsp; <span style="color:#ef4444">━</span> rejected (collision or too much acceleration) &nbsp; <span style="color:${c.green}">━</span> cheapest<br>` +
      `s = ${S.s.toFixed(1)} m · d = ${S.d.toFixed(2)} m · speed ${S.sv.toFixed(1)} m/s${S.best ? "" : " · no safe candidate, braking"}`);
  }
  reset();
});

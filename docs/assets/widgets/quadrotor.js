/* Planar quadrotor following a trajectory (a 2D cut of PythonRobotics AerialNavigation/drone_3d_trajectory_following).
 *   m ÿ = −F sin φ,   m z̈ = F cos φ − m g,   I φ̈ = τ
 * Cascaded control: the position loop asks for an acceleration; total thrust F handles height, and tilting
 * the thrust (a commanded roll φ_c) handles sideways motion; a fast attitude loop makes φ follow φ_c.
 *   F = m (g + z̈_d + K_p e_z + K_d ė_z),   φ_c = −(ÿ_d + K_p e_y + K_d ė_y) / g,   τ = I (K_φ (φ_c − φ) − K_ω φ̇)
 */
KB.register("quadrotor", (el) => {
  const WP = [[-3, 1], [3, 1], [3, 5], [-3, 5]], G = 9.81, M = 0.5, I = 0.004, ARM = 0.18;
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "T", label: "Seconds per leg", min: 0.8, max: 6, step: 0.1, value: 3 },
      { k: "kp", label: "Position gain K_p", min: 0.5, max: 30, step: 0.5, value: 8 },
      { k: "katt", label: "Attitude gain K_φ", min: 20, max: 1500, step: 10, value: 400 },
      { k: "mass", label: "True mass / mass the controller assumes", min: 0.6, max: 1.6, step: 0.05, value: 1 },
      { k: "go", button: "Restart" },
    ],
    onChange: () => reset(), onButton: () => reset(),
  }, null);
  let S, anim;
  function quintic(p0, p1, T) { // rest to rest
    return (t) => { const s = Math.min(1, Math.max(0, t / T)), d = p1 - p0;
      return [p0 + d * (10 * s ** 3 - 15 * s ** 4 + 6 * s ** 5), (d * (30 * s ** 2 - 60 * s ** 3 + 30 * s ** 4)) / T, (d * (60 * s - 180 * s ** 2 + 120 * s ** 3)) / (T * T)]; };
  }
  function ref(t) {
    const T = w.p.T, k = Math.floor(t / T) % 4, a = WP[k], b = WP[(k + 1) % 4], tt = t - Math.floor(t / T) * T;
    return [quintic(a[0], b[0], T)(tt), quintic(a[1], b[1], T)(tt)];
  }
  function reset() {
    S = { t: 0, y: WP[0][0], z: WP[0][1], phi: 0, vy: 0, vz: 0, om: 0, trail: [], des: [], err: 0, n: 0, F: M * G, tau: 0 };
    if (!anim || !anim.running) anim = KB.loop(w, (dt) => { const h = 0.002; for (let t = 0; t < Math.max(dt, 0.016); t += h) step(h); draw(); return true; });
  }
  function step(h) {
    const [ry, rz] = ref(S.t), kp = w.p.kp, kd = 2 * Math.sqrt(kp), m = M * w.p.mass;
    const F = Math.max(0, Math.min(4 * M * G, M * (G + rz[2] + kp * (rz[0] - S.z) + kd * (rz[1] - S.vz))));
    const phic = Math.max(-0.6, Math.min(0.6, -(ry[2] + kp * (ry[0] - S.y) + kd * (ry[1] - S.vy)) / G));
    const ka = w.p.katt, kw = 2 * Math.sqrt(ka), tau = I * (ka * (phic - S.phi) - kw * S.om);
    S.vy += (-F * Math.sin(S.phi) / m) * h; S.vz += (F * Math.cos(S.phi) / m - G) * h; S.om += (tau / I) * h;
    S.y += S.vy * h; S.z += S.vz * h; S.phi += S.om * h; S.t += h; S.F = F; S.tau = tau;
    if (Math.round(S.t / h) % 10 === 0) { S.trail.push([S.y, S.z]); S.des.push([ry[0], rz[0]]); if (S.trail.length > 1500) { S.trail.shift(); S.des.shift(); } S.err += Math.hypot(ry[0] - S.y, rz[0] - S.z); S.n++; }
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.axes(g, [-5, 5], [-0.5, 6.5], { equal: true, xlabel: "y [m]", ylabel: "z [m]" });
    KB.path(ctx, v, [...WP, WP[0]], c.faint, 1, [5, 5]);
    KB.path(ctx, v, S.trail, c.line, 2);
    const [ry, rz] = ref(S.t); KB.dot(ctx, v, ry[0], rz[0], 4, c.red);
    // drone body
    const cp = Math.cos(S.phi), sp = Math.sin(S.phi), L = (ARM / 0.18) * 0.45;
    const left = [S.y - L * cp, S.z - L * sp], right = [S.y + L * cp, S.z + L * sp];
    KB.path(ctx, v, [left, right], c.fg, 4);
    [left, right].forEach((p) => { KB.path(ctx, v, [[p[0] - 0.18 * cp, p[1] - 0.18 * sp], [p[0] + 0.18 * cp, p[1] + 0.18 * sp]], c.acc, 3);
      const f = (S.F / (M * G)) * 0.35; KB.path(ctx, v, [p, [p[0] - f * sp, p[1] + f * cp]], c.amber, 2); });
    w.say(`<span style="color:${c.red}">●</span> reference point &nbsp; <span style="color:${c.line}">━</span> flown path &nbsp; <span style="color:${c.amber}">↑</span> thrust · ` +
      `t = ${S.t.toFixed(1)} s · roll ${((S.phi * 180) / Math.PI).toFixed(1)}° · thrust ${(S.F / (M * G)).toFixed(2)} × hover · mean tracking error ${(S.err / Math.max(1, S.n)).toFixed(3)} m`);
  }
  reset();
});

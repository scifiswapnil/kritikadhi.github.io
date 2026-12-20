/* Reeds-Shepp paths (ported from PythonRobotics PathPlanning/ReedsSheppPath, MIT). A car that may drive forward
 * AND backward with minimum turning radius ρ. Candidate words come from a few base families (CSC, CCC, CCCC,
 * CCSC, CSCC, CCSCC); "time flip" (reverse every segment) and "reflect" (swap L and R) generate the rest.
 * Negative segment length = reverse. Length = ρ Σ |segments|.
 */
KB.register("reeds-shepp", (el) => {
  const w = KB.ui(el, {
    height: 330,
    caption: "Drag the start (green) or goal (red) car. Blue segments drive forward, orange segments reverse.",
    controls: [
      { k: "rho", label: "Turning radius ρ [m]", min: 0.3, max: 4, step: 0.05, value: 1.5 },
      { k: "th0", label: "Start heading [deg]", min: -180, max: 180, step: 5, value: 0 },
      { k: "th1", label: "Goal heading [deg]", min: -180, max: 180, step: 5, value: 0 },
      { k: "cmp", check: true, label: "Show the best forward-only candidate", value: true },
    ],
  }, draw);
  let A = [1, 1], B = [3, 2.2], view, drag = null;
  const PI = Math.PI, polar = (x, y) => [Math.hypot(x, y), Math.atan2(y, x)];
  const mod2pi = (x) => { let v = x % (Math.sign(x || 1) * 2 * PI); if (v < -PI) v += 2 * PI; else if (v > PI) v -= 2 * PI; return v; };
  const F = [
    (x, y, phi) => { const [u, t] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)); if (t >= 0 && t <= PI) { const v = mod2pi(phi - t); if (v >= 0 && v <= PI) return [[t, u, v], "LSL"]; } },
    (x, y, phi) => { let [u1, t1] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi)); u1 *= u1; if (u1 >= 4) { const u = Math.sqrt(u1 - 4), t = mod2pi(t1 + Math.atan2(2, u)), v = mod2pi(t - phi); if (t >= 0 && v >= 0) return [[t, u, v], "LSR"]; } },
    (x, y, phi) => { const [u1, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)); if (u1 <= 4) { const A = Math.acos(0.25 * u1), t = mod2pi(A + th + PI / 2), u = mod2pi(PI - 2 * A), v = mod2pi(phi - t - u); return [[t, -u, v], "LRL"]; } },
    (x, y, phi) => { const [u1, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)); if (u1 <= 4) { const A = Math.acos(0.25 * u1), t = mod2pi(A + th + PI / 2), u = mod2pi(PI - 2 * A), v = mod2pi(-phi + t + u); return [[t, -u, -v], "LRL"]; } },
    (x, y, phi) => { const [u1, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)); if (u1 <= 4) { const u = Math.acos(1 - u1 * u1 * 0.125), A = Math.asin((2 * Math.sin(u)) / u1), t = mod2pi(-A + th + PI / 2), v = mod2pi(t - u - phi); return [[t, u, -v], "LRL"]; } },
    (x, y, phi) => { const [u1, th] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi)); if (u1 <= 2) { const A = Math.acos((u1 + 2) * 0.25), t = mod2pi(th + A + PI / 2), u = mod2pi(A), v = mod2pi(phi - t + 2 * u); if (t >= 0 && u >= 0 && v >= 0) return [[t, u, -u, -v], "LRLR"]; } },
    (x, y, phi) => { const [u1, th] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi)), u2 = (20 - u1 * u1) / 16; if (u2 >= 0 && u2 <= 1) { const u = Math.acos(u2), A = Math.asin((2 * Math.sin(u)) / u1), t = mod2pi(th + A + PI / 2), v = mod2pi(t - phi); if (t >= 0 && v >= 0) return [[t, -u, -u, v], "LRLR"]; } },
    (x, y, phi) => { const [u1, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)); if (u1 >= 2) { const s = Math.sqrt(u1 * u1 - 4), u = s - 2, A = Math.atan2(2, s), t = mod2pi(th + A + PI / 2), v = mod2pi(t - phi + PI / 2); if (t >= 0 && v >= 0) return [[t, -PI / 2, -u, -v], "LRSL"]; } },
    (x, y, phi) => { const [u1, th] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi)); if (u1 >= 2) { const t = mod2pi(th + PI / 2), u = u1 - 2, v = mod2pi(phi - t - PI / 2); if (t >= 0 && v >= 0) return [[t, -PI / 2, -u, -v], "LRSR"]; } },
    (x, y, phi) => { const [u1, th] = polar(x - Math.sin(phi), y - 1 + Math.cos(phi)); if (u1 >= 2) { const s = Math.sqrt(u1 * u1 - 4), u = s - 2, A = Math.atan2(s, 2), t = mod2pi(th - A + PI / 2), v = mod2pi(t - phi - PI / 2); if (t >= 0 && v >= 0) return [[t, u, PI / 2, -v], "LSRL"]; } },
    (x, y, phi) => { const [u1, th] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi)); if (u1 >= 2) { const t = mod2pi(th), u = u1 - 2, v = mod2pi(phi - t - PI / 2); if (t >= 0 && v >= 0) return [[t, u, PI / 2, -v], "LSLR"]; } },
    (x, y, phi) => { const [u1, th] = polar(x + Math.sin(phi), y - 1 - Math.cos(phi)); if (u1 >= 4) { const s = Math.sqrt(u1 * u1 - 4), u = s - 4, A = Math.atan2(2, s), t = mod2pi(th + A + PI / 2), v = mod2pi(t - phi); if (t >= 0 && v >= 0) return [[t, -PI / 2, -u, -PI / 2, v], "LRSLR"]; } },
  ];
  const refl = (wd) => wd.replace(/[LR]/g, (m) => (m === "L" ? "R" : "L"));
  function candidates(q0, q1, rho) {
    const dx = q1[0] - q0[0], dy = q1[1] - q0[1], dth = q1[2] - q0[2], c = Math.cos(q0[2]), s = Math.sin(q0[2]);
    const x = (c * dx + s * dy) / rho, y = (-s * dx + c * dy) / rho, out = [];
    F.forEach((f) => {
      const add = (r, flip, rf) => { if (!r) return; let [L, wd] = r; if (flip) L = L.map((v) => -v); if (rf) wd = refl(wd); out.push({ L, wd }); };
      add(f(x, y, dth), false, false); add(f(-x, y, -dth), true, false); add(f(x, -y, -dth), false, true); add(f(-x, -y, dth), true, true);
    });
    return out;
  }
  function trace(c, q0, rho) {
    let [x, y, th] = q0; const segs = [];
    c.wd.split("").forEach((m, i) => {
      const len = c.L[i], dir = Math.sign(len) || 1, n = Math.max(2, Math.ceil((Math.abs(len) * rho) / 0.04)), pts = [[x, y]];
      for (let k = 0; k < n; k++) {
        const d = len / n;   // normalised: radians for arcs, distance/ρ for straights
        if (m === "S") { x += d * rho * Math.cos(th); y += d * rho * Math.sin(th); }
        else { const sg = m === "L" ? 1 : -1, nth = th + sg * d; x += sg * rho * (Math.sin(nth) - Math.sin(th)); y -= sg * rho * (Math.cos(nth) - Math.cos(th)); th = nth; }
        pts.push([x, y]);
      }
      segs.push({ pts, dir });
    });
    return { segs, end: [x, y, th] };
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g, rho = w.p.rho;
    view = KB.axes(g, [-5, 9], [-4, 7], { equal: true, nolabels: true });
    const q0 = [A[0], A[1], (w.p.th0 * PI) / 180], q1 = [B[0], B[1], (w.p.th1 * PI) / 180];
    let best = null, n = 0;
    candidates(q0, q1, rho).forEach((cd) => {
      const tr = trace(cd, q0, rho);
      if (Math.hypot(tr.end[0] - q1[0], tr.end[1] - q1[1]) + Math.abs(KB.wrap(tr.end[2] - q1[2])) > 0.05) return;   // guard: must land on the goal
      n++; const len = rho * cd.L.reduce((a, v) => a + Math.abs(v), 0);
      if (!best || len < best.len) best = { ...cd, tr, len };
    });
    let dub = null;
    if (w.p.cmp) {   // forward-only comparison: best word whose segments are all positive
      candidates(q0, q1, rho).filter((cd) => cd.L.every((v) => v >= 0)).forEach((cd) => {
        const tr = trace(cd, q0, rho); if (Math.hypot(tr.end[0] - q1[0], tr.end[1] - q1[1]) + Math.abs(KB.wrap(tr.end[2] - q1[2])) > 0.05) return;
        const len = rho * cd.L.reduce((a, v) => a + v, 0); if (!dub || len < dub.len) dub = { tr, len, wd: cd.wd };
      });
      if (dub) dub.tr.segs.forEach((s) => KB.path(ctx, view, s.pts, "rgba(124,58,237,.45)", 1.5, [5, 4]));
    }
    if (best) best.tr.segs.forEach((s) => KB.path(ctx, view, s.pts, s.dir > 0 ? c.line : c.amber, 3));
    [[A, q0[2], c.green], [B, q1[2], c.red]].forEach(([p, th, col]) => KB.pose(ctx, view, p[0], p[1], th, col, 13));
    const words = best ? best.wd.split("").map((m, i) => m + (best.L[i] < 0 ? "⁻" : "⁺")).join(" ") : "–";
    w.say(`shortest Reeds-Shepp path: <b>${words}</b> (⁺ forward, ⁻ reverse) · ${best ? best.len.toFixed(2) : "–"} m · ${n} valid candidates` +
      (dub ? ` · <span style="color:#7c3aed">- -</span> best forward-only candidate ${dub.wd} ${dub.len.toFixed(2)} m` : ""));
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") drag = Math.hypot(x - A[0], y - A[1]) < 0.8 ? A : Math.hypot(x - B[0], y - B[1]) < 0.8 ? B : null;
    else if (kind === "drag" && drag) { drag[0] = x; drag[1] = y; draw(); } else if (kind === "up") drag = null;
  });
});

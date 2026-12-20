/* Dubins paths (after PythonRobotics PathPlanning/DubinsPath). A car that only drives forward with a minimum
 * turning radius ρ: the shortest path between two poses is one of six words made of Left arcs, Right arcs
 * and Straight lines:  LSL, RSR, LSR, RSL, RLR, LRL.  Length = ρ (t + p + q).
 * Drag the start (green) or goal (red); the sliders set their headings.
 */
KB.register("dubins", (el) => {
  const w = KB.ui(el, {
    height: 330,
    caption: "Drag the start (green) or goal (red) car.",
    controls: [
      { k: "rho", label: "Turning radius ρ [m]", min: 0.3, max: 4, step: 0.05, value: 1.5 },
      { k: "th0", label: "Start heading [deg]", min: -180, max: 180, step: 5, value: 0 },
      { k: "th1", label: "Goal heading [deg]", min: -180, max: 180, step: 5, value: 90 },
      { k: "all", check: true, label: "Show all six candidates", value: true },
    ],
  }, draw);
  let A = [1, 1], B = [7, 4], view, drag = null;
  const mod = (x) => ((x % (2 * Math.PI)) + 2 * Math.PI) % (2 * Math.PI);
  function words(d, a, b) {
    const sa = Math.sin(a), sb = Math.sin(b), ca = Math.cos(a), cb = Math.cos(b), cab = Math.cos(a - b), out = {};
    let tmp = 2 + d * d - 2 * cab + 2 * d * (sa - sb);
    if (tmp >= 0) { const at = Math.atan2(cb - ca, d + sa - sb); out.LSL = [mod(-a + at), Math.sqrt(tmp), mod(b - at)]; }
    tmp = 2 + d * d - 2 * cab + 2 * d * (sb - sa);
    if (tmp >= 0) { const at = Math.atan2(ca - cb, d - sa + sb); out.RSR = [mod(a - at), Math.sqrt(tmp), mod(-b + at)]; }
    tmp = -2 + d * d + 2 * cab + 2 * d * (sa + sb);
    if (tmp >= 0) { const p = Math.sqrt(tmp), at = Math.atan2(-ca - cb, d + sa + sb) - Math.atan2(-2, p); out.LSR = [mod(-a + at), p, mod(-mod(b) + at)]; }
    tmp = -2 + d * d + 2 * cab - 2 * d * (sa + sb);
    if (tmp >= 0) { const p = Math.sqrt(tmp), at = Math.atan2(ca + cb, d - sa - sb) - Math.atan2(2, p); out.RSL = [mod(a - at), p, mod(b - at)]; }
    tmp = (6 - d * d + 2 * cab + 2 * d * (sa - sb)) / 8;
    if (Math.abs(tmp) <= 1) { const p = mod(2 * Math.PI - Math.acos(tmp)), t = mod(a - Math.atan2(ca - cb, d - sa + sb) + p / 2); out.RLR = [t, p, mod(a - b - t + p)]; }
    tmp = (6 - d * d + 2 * cab + 2 * d * (sb - sa)) / 8;
    if (Math.abs(tmp) <= 1) { const p = mod(2 * Math.PI - Math.acos(tmp)), t = mod(-a - Math.atan2(ca - cb, d + sa - sb) + p / 2); out.LRL = [t, p, mod(mod(b) - a - t + p)]; }
    return out;
  }
  function trace(word, segs, x0, y0, th0, rho) {
    let x = x0, y = y0, th = th0; const pts = [[x, y]];
    word.split("").forEach((m, i) => {
      const L = segs[i] * rho, n = Math.max(2, Math.ceil(L / 0.05)), ds = L / n;
      for (let k = 0; k < n; k++) {
        if (m === "S") { x += ds * Math.cos(th); y += ds * Math.sin(th); }
        else { const s = m === "L" ? 1 : -1, dth = (s * ds) / rho; x += rho * s * (Math.sin(th + dth) - Math.sin(th)); y -= rho * s * (Math.cos(th + dth) - Math.cos(th)); th += dth; }
        pts.push([x, y]);
      }
    });
    return { pts, end: [x, y, th] };
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    view = KB.axes(g, [-4, 12], [-4, 9], { equal: true, nolabels: true });
    const rho = w.p.rho, th0 = (w.p.th0 * Math.PI) / 180, th1 = (w.p.th1 * Math.PI) / 180;
    const dx = B[0] - A[0], dy = B[1] - A[1], D = Math.hypot(dx, dy), phi = Math.atan2(dy, dx);
    const cand = words(D / rho, mod(th0 - phi), mod(th1 - phi));
    let best = null; const res = [];
    Object.entries(cand).forEach(([word, s]) => {
      const tr = trace(word, s, A[0], A[1], th0, rho), err = Math.hypot(tr.end[0] - B[0], tr.end[1] - B[1]) + Math.abs(KB.wrap(tr.end[2] - th1));
      if (err > 0.05) return;   // numerical guard: drop a word that does not land on the goal
      const len = rho * (s[0] + s[1] + s[2]); res.push({ word, len, tr }); if (!best || len < best.len) best = { word, len, tr };
    });
    if (w.p.all) res.forEach((r) => r !== best && KB.path(ctx, view, r.tr.pts, "rgba(124,58,237,.35)", 1.4, [5, 4]));
    if (best) KB.path(ctx, view, best.tr.pts, c.line, 3);
    [[A, th0, c.green], [B, th1, c.red]].forEach(([p, th, col]) => {
      ctx.strokeStyle = col; ctx.globalAlpha = 0.35; ctx.setLineDash([2, 3]);
      [1, -1].forEach((s) => { ctx.beginPath(); ctx.arc(view.X(p[0] - s * rho * Math.sin(th)), view.Y(p[1] + s * rho * Math.cos(th)), rho * view.s, 0, 2 * Math.PI); ctx.stroke(); });
      ctx.setLineDash([]); ctx.globalAlpha = 1; KB.pose(ctx, view, p[0], p[1], th, col, 13);
    });
    res.sort((a, b) => a.len - b.len);
    w.say(`shortest: <b>${best ? best.word : "–"}</b> ${best ? best.len.toFixed(2) + " m" : ""} · others: ${res.slice(1).map((r) => `${r.word} ${r.len.toFixed(2)}`).join(", ")} · dotted circles = tightest turns`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") drag = Math.hypot(x - A[0], y - A[1]) < 0.8 ? A : Math.hypot(x - B[0], y - B[1]) < 0.8 ? B : null;
    else if (kind === "drag" && drag) { drag[0] = x; drag[1] = y; draw(); }
    else if (kind === "up") drag = null;
  });
});

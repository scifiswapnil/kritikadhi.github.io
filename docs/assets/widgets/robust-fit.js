/* Robust estimation with outliers: fit a line y = a x + b.
 * Least squares minimises Σ r²; an M-estimator minimises Σ ρ(r). Iteratively reweighted least squares
 * (IRLS) solves it by alternating: weights w = ρ'(r)/(2r) from the current residuals, then a weighted
 * least-squares fit. Graduated non-convexity (GNC) starts from a convex version of ρ and tightens it.
 * RANSAC instead samples minimal sets (two points) and keeps the line with most inliers.
 */
KB.register("robust-fit", (el) => {
  const LOSSES = ["Least squares", "Huber", "Geman-McClure", "Truncated least squares", "RANSAC"];
  const w = KB.ui(el, {
    height: 380,
    controls: [
      { k: "out", label: "Outlier fraction", min: 0, max: 0.8, step: 0.05, value: 0.4 },
      { k: "loss", label: "Method", options: LOSSES, value: "Geman-McClure" },
      { k: "gnc", check: true, label: "Graduated non-convexity (GNC)", value: false },
      { k: "c", label: "Inlier threshold c", min: 0.2, max: 3, step: 0.05, value: 0.8 },
      { k: "seed", button: "New data" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 3;
  const A = 0.5, B = 1;

  function data() {
    const r = KB.rng(seed), pts = [], n = 40, no = Math.round(n * w.p.out);
    for (let i = 0; i < n - no; i++) { const x = r() * 10; pts.push({ x, y: A * x + B + 0.25 * r.normal(), out: false }); }
    // Outliers: most scattered, every fourth in a misleading cluster (like a repeated structure matched wrongly).
    for (let i = 0; i < no; i++) {
      if (i % 4) pts.push({ x: r() * 10, y: r() * 9.5 - 1.5, out: true });
      else pts.push({ x: 6.5 + 2.5 * r(), y: 0.2 + 1.2 * r(), out: true });
    }
    return pts;
  }
  function wls(pts, wt) {
    let sw = 0, sx = 0, sy = 0, sxx = 0, sxy = 0;
    pts.forEach((p, i) => { const k = wt[i]; sw += k; sx += k * p.x; sy += k * p.y; sxx += k * p.x * p.x; sxy += k * p.x * p.y; });
    const det = sw * sxx - sx * sx;
    if (sw < 1e-9 || Math.abs(det) < 1e-9) return null;
    return [(sw * sxy - sx * sy) / det, (sxx * sy - sx * sxy) / det];
  }
  const rho = {
    "Least squares": (r) => r * r,
    Huber: (r, c) => (Math.abs(r) <= c ? r * r : 2 * c * Math.abs(r) - c * c),
    "Geman-McClure": (r, c) => (c * c * r * r) / (c * c + r * r),
    "Truncated least squares": (r, c) => Math.min(r * r, c * c),
    RANSAC: (r, c) => (Math.abs(r) <= c ? 0 : 1),
  };
  function weight(loss, r, c, mu) {
    const r2 = r * r, c2 = c * c;
    if (loss === "Huber") return Math.abs(r) <= c ? 1 : c / Math.abs(r);
    if (loss === "Geman-McClure") { const m = mu ?? 1; return (m * c2 / (m * c2 + r2)) ** 2; }
    if (loss === "Truncated least squares") {
      if (mu == null) return r2 <= c2 ? 1 : 0;
      if (r2 <= (mu / (mu + 1)) * c2) return 1;
      if (r2 >= ((mu + 1) / mu) * c2) return 0;
      return (c / Math.abs(r)) * Math.sqrt(mu * (mu + 1)) - mu;
    }
    return 1;
  }

  function solve(pts) {
    const loss = w.p.loss, c = w.p.c, n = pts.length;
    let wt = new Array(n).fill(1), line = wls(pts, wt), its = 0;
    const ls = line;
    if (loss === "Least squares") return { line, wt, its, ls };
    if (loss === "RANSAC") {
      const r = KB.rng(99 + seed); let best = -1, bestIn = null;
      for (let k = 0; k < 200; k++) {
        const i = Math.floor(r() * n), j = Math.floor(r() * n); if (i === j || Math.abs(pts[i].x - pts[j].x) < 1e-6) continue;
        const a = (pts[j].y - pts[i].y) / (pts[j].x - pts[i].x), b = pts[i].y - a * pts[i].x;
        const inl = pts.map((p) => (Math.abs(p.y - a * p.x - b) <= c ? 1 : 0)), cnt = inl.reduce((s, v) => s + v, 0);
        if (cnt > best) { best = cnt; bestIn = inl; }
      }
      wt = bestIn; line = wls(pts, wt) || line; its = 200;
      return { line, wt, its, ls };
    }
    const useGnc = w.p.gnc && loss !== "Huber";
    let mu = null;
    if (useGnc) {
      const rmax2 = Math.max(...pts.map((p) => (p.y - line[0] * p.x - line[1]) ** 2));
      mu = loss === "Geman-McClure" ? Math.max(1, 2 * rmax2 / (c * c)) : Math.max(1e-3, (c * c) / (2 * rmax2 - c * c));
    }
    for (its = 1; its <= 200; its++) {
      wt = pts.map((p) => weight(loss, p.y - line[0] * p.x - line[1], c, mu));
      const nl = wls(pts, wt); if (!nl) break;
      const moved = Math.abs(nl[0] - line[0]) + Math.abs(nl[1] - line[1]); line = nl;
      if (useGnc) {
        if (loss === "Geman-McClure") { if (mu <= 1 && moved < 1e-6) break; mu = Math.max(1, mu / 1.4); }
        else { if (mu > 1e4 && moved < 1e-6) break; mu *= 1.4; }
      } else if (moved < 1e-7) break;
    }
    return { line, wt, its, ls };
  }

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const pts = data(), S = solve(pts);
    const inset = W > 520 ? 170 : 0;
    const v = KB.axes(g, [0, 10], [-1.5, 8], { width: W - inset, xlabel: "x", ylabel: "y" });
    const line = (ab, col, wd, dash) => ab && KB.path(ctx, v, [[0, ab[1]], [10, ab[0] * 10 + ab[1]]], col, wd, dash);
    if (S.line) { // inlier band
      ctx.fillStyle = c.line; ctx.globalAlpha = 0.08; ctx.beginPath();
      ctx.moveTo(v.X(0), v.Y(S.line[1] + w.p.c)); ctx.lineTo(v.X(10), v.Y(S.line[0] * 10 + S.line[1] + w.p.c));
      ctx.lineTo(v.X(10), v.Y(S.line[0] * 10 + S.line[1] - w.p.c)); ctx.lineTo(v.X(0), v.Y(S.line[1] - w.p.c)); ctx.fill(); ctx.globalAlpha = 1;
    }
    line([A, B], c.fg, 1.2, [5, 4]);
    if (w.p.loss !== "Least squares") line(S.ls, c.amber, 1.2);
    line(S.line, c.line, 2.5);
    pts.forEach((p, i) => {
      const wt = Math.max(0, Math.min(1, S.wt[i]));
      ctx.beginPath(); ctx.arc(v.X(p.x), v.Y(p.y), 4, 0, 2 * Math.PI);
      ctx.fillStyle = p.out ? c.red : c.green; ctx.globalAlpha = 0.15 + 0.85 * wt; ctx.fill(); ctx.globalAlpha = 1;
      if (p.out) { ctx.strokeStyle = c.red; ctx.lineWidth = 1; ctx.stroke(); }
    });
    // Inset: the loss and its weight function.
    if (inset) {
      const ox = W - inset + 16, oy = 14, iw = inset - 26, ih = 120, cc = w.p.c, loss = w.p.loss;
      const vi = KB.view({ x: ox, y: oy, w: iw, h: ih }, [-3 * cc, 3 * cc], [0, 4 * cc * cc]);
      ctx.strokeStyle = c.grid; ctx.strokeRect(ox, oy, iw, ih);
      const f = rho[loss], pl = [], wl = [];
      for (let i = 0; i <= 80; i++) { const r = -3 * cc + (6 * cc * i) / 80; pl.push([r, Math.min(4 * cc * cc, loss === "RANSAC" ? f(r, cc) * cc * cc * 2 : f(r, cc))]); wl.push([r, weight(loss === "RANSAC" ? "Truncated least squares" : loss, r, cc) * 4 * cc * cc]); }
      KB.path(ctx, vi, pl.map(([r]) => [r, r * r]).filter((q) => q[1] <= 4 * cc * cc), c.faint, 1, [3, 3]);
      KB.path(ctx, vi, pl, c.line, 2);
      KB.path(ctx, vi, wl, c.acc, 1.5);
      ctx.fillStyle = c.muted; ctx.fillText("loss ρ(r)", ox + 4, oy + 12); ctx.fillStyle = c.acc; ctx.fillText("weight w(r)", ox + 4, oy + 25);
      ctx.fillStyle = c.faint; ctx.fillText("residual r", ox + iw - 52, oy + ih + 12);
    }
    const err = S.line ? Math.hypot(S.line[0] - A, (S.line[1] - B) / 5) : NaN;
    const kept = S.wt.filter((x) => x > 0.5).length, outKept = pts.filter((p, i) => p.out && S.wt[i] > 0.5).length;
    w.say(`<span style="color:${c.green}">●</span> inliers &nbsp;<span style="color:${c.red}">●</span> outliers (faded = low weight) &nbsp;<b>- -</b> truth &nbsp;` +
      `${w.p.loss !== "Least squares" ? `<span style="color:${c.amber}">━</span> plain least squares &nbsp;` : ""}<span style="color:${c.line}">━</span> estimate<br>` +
      (S.line ? `slope ${S.line[0].toFixed(2)} (true 0.50), intercept ${S.line[1].toFixed(2)} (true 1.00) · ` : "") +
      `${kept} points trusted, ${outKept} of them outliers · ${S.its} iterations · ${err < 0.08 ? "<b>good fit</b>" : "<b>fooled by outliers</b>"}`);
  }
});

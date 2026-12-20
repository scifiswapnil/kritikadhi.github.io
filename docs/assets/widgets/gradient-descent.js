/* Walking downhill on a cost surface f(x, y).
 *   gradient descent:  x ← x − α ∇f
 *   momentum:          v ← β v − α ∇f;  x ← x + v
 *   Newton:            x ← x − H⁻¹ ∇f        (uses curvature; Gauss–Newton approximates H by JᵀJ)
 * Click or tap the plot to choose a new start point.
 */
KB.register("gradient-descent", (el) => {
  const fns = {
    "stretched bowl": {
      f: (x, y, k) => 0.5 * (x * x + k * y * y), g: (x, y, k) => [x, k * y], H: (x, y, k) => [[1, 0], [0, k]], r: [-3, 3], start: [-2.6, 1.4] },
    "banana (Rosenbrock)": {
      f: (x, y) => (1 - x) ** 2 + 10 * (y - x * x) ** 2, g: (x, y) => [-2 * (1 - x) - 40 * x * (y - x * x), 20 * (y - x * x)],
      H: (x, y) => [[2 - 40 * (y - x * x) + 80 * x * x, -40 * x], [-40 * x, 20]], r: [-2, 2], start: [-1.6, 1.8] },
    "two valleys": {
      f: (x, y) => (x * x - 1) ** 2 + 0.6 * y * y + 0.25 * x, g: (x, y) => [4 * x * (x * x - 1) + 0.25, 1.2 * y],
      H: (x, y) => [[12 * x * x - 4, 0], [0, 1.2]], r: [-2, 2], start: [0.3, 1.5] },
  };
  let start = null;
  const w = KB.ui(el, {
    height: 320,
    caption: "Darker is lower cost. The white star is the true minimum. Tap anywhere to start from there.",
    controls: [
      { k: "fn", label: "Cost surface", options: Object.keys(fns), value: "stretched bowl" },
      { k: "m", label: "Method", options: ["gradient descent", "momentum", "Newton"], value: "gradient descent" },
      { k: "lr", label: "step size α", min: 0.005, max: 1, step: 0.005, value: 0.15 },
      { k: "k", label: "bowl stretch (condition number)", min: 1, max: 30, step: 1, value: 10 },
      { k: "n", label: "iterations", min: 5, max: 200, step: 5, value: 40 },
    ],
    onChange(k) { if (k === "fn") start = null; draw(); },
  }, draw);
  let view = null, cache = null;
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const F = fns[w.p.fn], K = w.p.k;
    const v = (view = KB.view({ x: 8, y: 8, w: W - 16, h: H - 16 }, F.r, F.r, true));
    const key = w.p.fn + K + W + H + c.line;
    if (!cache || cache.key !== key) {
      const n = 120, img = ctx.createImageData(n, n), vals = [];
      for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
        const x = F.r[0] + ((i + 0.5) / n) * (F.r[1] - F.r[0]), y = F.r[1] - ((j + 0.5) / n) * (F.r[1] - F.r[0]);
        vals.push(Math.log(1e-3 + F.f(x, y, K) - (w.p.fn === "two valleys" ? -0.3 : 0)));
      }
      const lo = Math.min(...vals), hi = Math.max(...vals);
      vals.forEach((q, i) => { const t = (q - lo) / (hi - lo), band = Math.floor(t * 14) % 2 ? 0.92 : 1, s = (40 + 200 * t) * band;
        img.data.set([s * 0.55, s * 0.75, s, 255], 4 * i); });
      const off = document.createElement("canvas"); off.width = n; off.height = n; off.getContext("2d").putImageData(img, 0, 0);
      cache = { key, off };
    }
    ctx.imageSmoothingEnabled = true; ctx.drawImage(cache.off, v.box.x, v.box.y, v.box.w, v.box.h);
    // run the optimiser
    let p = start || F.start, vel = [0, 0]; const pts = [p.slice()]; let diverged = false;
    for (let i = 0; i < w.p.n; i++) {
      const gr = F.g(p[0], p[1], K);
      if (w.p.m === "Newton") { const Hm = F.H(p[0], p[1], K), Hi = KB.M.inv(Hm); p = [p[0] - (Hi[0][0] * gr[0] + Hi[0][1] * gr[1]), p[1] - (Hi[1][0] * gr[0] + Hi[1][1] * gr[1])]; }
      else if (w.p.m === "momentum") { vel = [0.8 * vel[0] - w.p.lr * gr[0], 0.8 * vel[1] - w.p.lr * gr[1]]; p = [p[0] + vel[0], p[1] + vel[1]]; }
      else p = [p[0] - w.p.lr * gr[0], p[1] - w.p.lr * gr[1]];
      if (!isFinite(p[0]) || Math.abs(p[0]) > 50 || Math.abs(p[1]) > 50) { diverged = true; break; }
      pts.push(p.slice());
    }
    ctx.save(); ctx.beginPath(); ctx.rect(v.box.x, v.box.y, v.box.w, v.box.h); ctx.clip();
    KB.path(ctx, v, pts, "#fbbf24", 2); pts.forEach((q, i) => KB.dot(ctx, v, q[0], q[1], i ? 2.5 : 5, i ? "#fbbf24" : "#ffffff"));
    ctx.restore();
    const opt = w.p.fn === "stretched bowl" ? [0, 0] : w.p.fn.startsWith("banana") ? [1, 1] : [-1.03, 0];
    ctx.fillStyle = "#fff"; ctx.font = "16px sans-serif"; ctx.fillText("★", v.X(opt[0]) - 6, v.Y(opt[1]) + 6); ctx.font = "11px Inter, sans-serif";
    const last = pts[pts.length - 1], fv = F.f(last[0], last[1], K);
    const lim = w.p.fn === "stretched bowl" ? ` · gradient descent is stable only for α < 2 / (largest curvature) = <b>${(2 / Math.max(1, K)).toFixed(3)}</b>` : "";
    w.say(diverged ? `<b>Diverged</b>: the step is too big for the steepest direction, so each step overshoots further${lim}.`
      : `after ${pts.length - 1} steps: (${last[0].toFixed(3)}, ${last[1].toFixed(3)}), cost ${fv.toFixed(4)} · distance to ★ ${Math.hypot(last[0] - opt[0], last[1] - opt[1]).toFixed(3)}${lim}`);
  }
  KB.pointer(w.canvas, () => view, (kind, x, y) => { if (kind === "down") { start = [x, y]; draw(); } });
  w.canvas.classList.add("kb-draggable");
});

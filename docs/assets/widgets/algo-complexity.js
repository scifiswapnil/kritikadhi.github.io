/* How running time grows with problem size, on a log-log plot, for the complexities robotics code meets.
 *   time ≈ (number of basic operations) × (time per operation)
 * Markers show real tasks: nearest-neighbour search for ICP done brute force (n²) or with a k-d tree (n log n).
 */
KB.register("algo-complexity", (el) => {
  const curves = [
    ["O(1)  hash lookup", (n) => 1], ["O(log n)  binary search, heap pop", (n) => Math.log2(n)],
    ["O(n)  one pass over a scan", (n) => n], ["O(n log n)  sort, k-d tree build + queries", (n) => n * Math.log2(n)],
    ["O(n²)  all pairs (brute-force matching)", (n) => n * n], ["O(n³)  dense matrix solve", (n) => n ** 3], ["O(2ⁿ)  try every subset", (n) => 2 ** Math.min(n, 1000)],
  ];
  const w = KB.ui(el, {
    height: 300,
    caption: "Horizontal: problem size n (points, cells, states). Vertical: estimated time. The dashed line is your time budget.",
    controls: [
      { k: "n", label: "problem size n = 10^x", min: 1, max: 7, step: 0.1, value: 4.5 },
      { k: "ns", label: "time per basic operation [ns] (Python ≈ 50, NumPy/C++ ≈ 1)", min: 0.5, max: 100, step: 0.5, value: 50 },
      { k: "budget", label: "time budget [ms] (e.g. one 10 Hz scan)", min: 1, max: 1000, step: 1, value: 100 },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const cols = [c.faint, c.green, c.line, c.acc, c.amber, c.red, c.pink];
    const v = KB.axes(g, [1, 7], [-9, 3], { xlabel: "log₁₀ n", ylabel: "log₁₀ seconds", xstep: 1, ystep: 2 });
    ctx.save(); ctx.beginPath(); ctx.rect(v.box.x, v.box.y, v.box.w, v.box.h); ctx.clip();
    KB.path(ctx, v, [[1, Math.log10(w.p.budget / 1000)], [7, Math.log10(w.p.budget / 1000)]], c.fg, 1.5, [6, 4]);
    curves.forEach(([name, f], i) => { const pts = []; for (let x = 1; x <= 7.001; x += 0.05) { const t = f(10 ** x) * w.p.ns * 1e-9; pts.push([x, Math.log10(Math.max(t, 1e-12))]); } KB.path(ctx, v, pts, cols[i], 2); });
    KB.path(ctx, v, [[w.p.n, -9], [w.p.n, 3]], c.muted, 1, [2, 3]);
    ctx.restore();
    ctx.font = "10px Inter, sans-serif";
    curves.forEach(([name], i) => { ctx.fillStyle = cols[i]; ctx.fillText(name, v.box.x + 8, v.box.y + 12 + i * 12); });
    const n = 10 ** w.p.n, rows = curves.map(([name, f]) => { const t = f(n) * w.p.ns * 1e-9; return [name.split("  ")[0], t]; });
    const fmt = (t) => t < 1e-3 ? (t * 1e6).toFixed(1) + " µs" : t < 1 ? (t * 1e3).toFixed(1) + " ms" : t < 3600 ? t.toFixed(1) + " s" : t < 3.15e9 ? (t / 3600).toFixed(1) + " h" : "longer than the universe";
    w.say(`n = ${Math.round(n).toLocaleString()}: ` + rows.slice(2, 6).map(([k, t]) => `${k} ${fmt(t)}${t * 1000 > w.p.budget ? " ✗" : ""}`).join(" · ") +
      ` · matching two ${Math.round(n).toLocaleString()}-point scans brute force needs n² = ${(n * n).toExponential(1)} distance checks; a k-d tree needs about ${(n * Math.log2(n)).toExponential(1)}.`);
  }
});

/* Two more ways to store obstacles on a grid (after PythonRobotics Mapping/gaussian_grid_map and DistanceMap).
 *  Gaussian grid map: each cell holds 1 - Φ(d / σ), where d is the distance to the nearest obstacle point,
 *    so cells near obstacles look "probably occupied" and the belief fades smoothly with distance.
 *  Distance map: each cell holds the distance to the nearest obstacle cell (unsigned), or with a minus sign
 *    inside obstacles (signed distance field). Computed with the Felzenszwalb-Huttenlocher squared-distance
 *    transform, one pass along rows and one along columns, like PythonRobotics' dt().
 * Click or drag on the grid to add or remove obstacle cells.
 * Usage: <div class="kb-widget" data-widget="grid-maps"></div>
 */
KB.register("grid-maps", (el) => {
  const NX = 48, NY = 28;
  const w = KB.ui(el, {
    height: 320,
    caption: "Click or drag to add or remove obstacles. Hover to read a cell.",
    controls: [
      { k: "mode", label: "Map", options: ["Gaussian grid map", "Distance map", "Signed distance map"], value: "Gaussian grid map" },
      { k: "sigma", label: "Gaussian σ [cells]", min: 0.5, max: 8, step: 0.1, value: 2.5 },
      { k: "clear", button: "Clear" },
    ],
    onButton: () => { occ.fill(0); draw(); },
  }, draw);
  const occ = new Uint8Array(NX * NY);
  const fillRect = (x0, y0, x1, y1) => { for (let y = y0; y <= y1; y++) for (let x = x0; x <= x1; x++) occ[y * NX + x] = 1; };
  fillRect(8, 6, 15, 12); fillRect(30, 15, 33, 25);
  for (let y = 0; y < NY; y++) for (let x = 0; x < NX; x++) if (Math.hypot(x - 22, y - 8) < 3.5) occ[y * NX + x] = 1;
  for (let x = 36; x < 46; x++) occ[4 * NX + x] = 1;
  let view = null, hover = null, paint = null;

  // 1D squared distance transform of f (Felzenszwalb & Huttenlocher), as in PythonRobotics DistanceMap.dt
  function dt1(f) {
    const n = f.length, d = new Float64Array(n), v = new Int32Array(n), z = new Float64Array(n + 1); let k = 0;
    v[0] = 0; z[0] = -Infinity; z[1] = Infinity;
    for (let q = 1; q < n; q++) {
      let s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]);
      while (s <= z[k]) { k--; s = ((f[q] + q * q) - (f[v[k]] + v[k] * v[k])) / (2 * q - 2 * v[k]); }
      k++; v[k] = q; z[k] = s; z[k + 1] = Infinity;
    }
    k = 0; for (let q = 0; q < n; q++) { while (z[k + 1] < q) k++; d[q] = (q - v[k]) ** 2 + f[v[k]]; }
    return d;
  }
  function edt(isSource) {   // Euclidean distance from every cell to the nearest "source" cell
    const BIG = 1e12, g = new Float64Array(NX * NY);
    for (let i = 0; i < NX * NY; i++) g[i] = isSource(i) ? 0 : BIG;
    for (let y = 0; y < NY; y++) { const row = dt1(Array.from({ length: NX }, (_, x) => g[y * NX + x])); for (let x = 0; x < NX; x++) g[y * NX + x] = row[x]; }
    for (let x = 0; x < NX; x++) { const col = dt1(Array.from({ length: NY }, (_, y) => g[y * NX + x])); for (let y = 0; y < NY; y++) g[y * NX + x] = col[y]; }
    return g.map(Math.sqrt);
  }
  const Phi = (x) => 0.5 * (1 + erf(x / Math.SQRT2));
  function erf(x) { const s = Math.sign(x), a = Math.abs(x), t = 1 / (1 + 0.3275911 * a);
    return s * (1 - (((((1.061405429 * t - 1.453152027) * t) + 1.421413741) * t - 0.284496736) * t + 0.254829592) * t * Math.exp(-a * a)); }

  function field() {
    const any = occ.some((o) => o);
    const out = edt((i) => occ[i] === 1);
    if (w.p.mode === "Gaussian grid map") return { v: out.map((d) => (any ? 1 - Phi(d / w.p.sigma) : 0)), kind: "p" };
    if (w.p.mode === "Distance map") return { v: out, kind: "d" };
    const inside = edt((i) => occ[i] === 0);           // distance to the nearest free cell, for cells inside obstacles
    return { v: out.map((d, i) => (occ[i] ? -inside[i] : d)), kind: "s" };
  }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    view = KB.view({ x: 4, y: 4, w: g.W - 8, h: g.H - 8 }, [0, NX], [0, NY], true);
    const v = view, cs = v.s, F = field();
    const vmax = F.kind === "p" ? 1 : Math.max(1, ...Array.from(F.v).map(Math.abs));
    for (let y = 0; y < NY; y++) for (let x = 0; x < NX; x++) {
      const i = y * NX + x, val = F.v[i];
      let col = c.line, a;
      if (F.kind === "p") a = val * 0.9;
      else if (F.kind === "d") a = 0.9 * (1 - Math.min(1, val / vmax));
      else { col = val < 0 ? c.red : c.line; a = val < 0 ? 0.3 + 0.6 * Math.min(1, -val / 4) : 0.9 * (1 - Math.min(1, val / vmax)); }
      ctx.fillStyle = c.card; ctx.fillRect(v.X(x), v.Y(y + 1), cs + 0.5, cs + 0.5);
      ctx.globalAlpha = a; ctx.fillStyle = col; ctx.fillRect(v.X(x), v.Y(y + 1), cs + 0.5, cs + 0.5); ctx.globalAlpha = 1;
      if (occ[i] && F.kind !== "s") { ctx.strokeStyle = c.fg; ctx.lineWidth = 1; ctx.strokeRect(v.X(x) + 1, v.Y(y + 1) + 1, cs - 2, cs - 2); }
    }
    // iso-lines every 3 cells for the distance maps
    if (F.kind !== "p") {
      ctx.fillStyle = c.fg;
      for (let y = 0; y < NY - 1; y++) for (let x = 0; x < NX - 1; x++) { const a = F.v[y * NX + x], b = F.v[y * NX + x + 1], d = F.v[(y + 1) * NX + x];
        for (const L of [0, 3, 6, 9, 12]) if ((a - L) * (b - L) < 0 || (a - L) * (d - L) < 0) { ctx.globalAlpha = L === 0 ? 0.9 : 0.35; ctx.fillRect(v.X(x + 1) - 1, v.Y(y + 1) - 1, 2, 2); } }
      ctx.globalAlpha = 1;
    }
    let read = "";
    if (hover) { const i = hover[1] * NX + hover[0], val = F.v[i];
      read = F.kind === "p" ? `cell (${hover[0]}, ${hover[1]}): occupancy ${val.toFixed(2)}` : `cell (${hover[0]}, ${hover[1]}): distance ${val.toFixed(2)} cells`; }
    const text = {
      p: `Cells near obstacles look likely occupied; σ sets how quickly the belief fades. Useful when obstacle positions are uncertain, for example from a noisy sensor.`,
      d: `Every cell knows how far the nearest obstacle is, in two quick passes over the grid. Planners use it for instant clearance checks (an elastic band, a robot of radius r fits wherever distance > r) and as a cost that keeps paths away from walls.`,
      s: `Negative inside obstacles (red), positive outside, zero on the boundary (dark line). Signed distance fields also give the direction out of an obstacle: the gradient. Trajectory optimisers such as CHOMP and many 3D mapping systems use them.`,
    }[F.kind];
    w.say(`${read ? `<b>${read}</b><br>` : ""}${text}`);
  }

  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    const cx = Math.floor(x), cy = Math.floor(y); const inGrid = cx >= 0 && cy >= 0 && cx < NX && cy < NY;
    if (kind === "down" && inGrid) { paint = occ[cy * NX + cx] ? 0 : 1; occ[cy * NX + cx] = paint; draw(); }
    else if (kind === "drag" && inGrid && paint !== null) { if (occ[cy * NX + cx] !== paint) { occ[cy * NX + cx] = paint; draw(); } }
    else if (kind === "up") paint = null;
    else if (kind === "move") { const hv = inGrid ? [cx, cy] : null; if (String(hv) !== String(hover)) { hover = hv; draw(); } }
  });
  w.canvas.classList.add("kb-draggable");
});

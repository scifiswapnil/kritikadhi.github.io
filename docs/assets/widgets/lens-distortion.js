/* Lens distortion (Brown-Conrady / OpenCV "plumb_bob") applied to a checkerboard.
 *   r² = x² + y²
 *   x_d = x (1 + k1 r² + k2 r⁴) + 2 p1 x y + p2 (r² + 2x²)
 *   y_d = y (1 + k1 r² + k2 r⁴) + p1 (r² + 2y²) + 2 p2 x y
 * x, y are normalised image coordinates (pixel offset from the centre divided by focal length).
 * Usage: <div class="kb-widget" data-widget="lens-distortion"></div>
 */
KB.register("lens-distortion", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "k1", label: "Radial k1", min: -0.5, max: 0.5, step: 0.01, value: -0.28 },
      { k: "k2", label: "Radial k2", min: -0.2, max: 0.2, step: 0.01, value: 0.07 },
      { k: "p1", label: "Tangential p1", min: -0.05, max: 0.05, step: 0.001, value: 0 },
      { k: "p2", label: "Tangential p2", min: -0.05, max: 0.05, step: 0.001, value: 0 },
      { k: "ideal", label: "Show ideal grid", check: true, value: true },
      { k: "reset", button: "No distortion" },
    ],
    onButton: () => { ["k1", "k2", "p1", "p2"].forEach((k) => w.set(k, 0)); draw(); },
  }, draw);
  const f = 600;                     // focal length in pixels, for the readout
  const XM = 0.8, YM = 0.6;          // half-size of the image in normalised units (≈ 960 × 720 px at f = 600)

  const distort = (x, y) => {
    const { k1, k2, p1, p2 } = w.p, r2 = x * x + y * y, rad = 1 + k1 * r2 + k2 * r2 * r2;
    return [x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x), y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y];
  };

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.view({ x: 10, y: 10, w: g.W - 20, h: g.H - 20 }, [-XM * 1.15, XM * 1.15], [-YM * 1.15, YM * 1.15], true);
    // sensor outline
    ctx.strokeStyle = c.faint; ctx.lineWidth = 1; ctx.strokeRect(v.X(-XM), v.Y(YM), v.X(XM) - v.X(-XM), v.Y(-YM) - v.Y(YM));
    const n = 8, sq = (2 * XM) / n, rows = Math.round((2 * YM) / sq);
    const quad = (i, j) => {
      const x0 = -XM + i * sq, y0 = -YM + j * sq, pts = [];
      const S = 6;
      for (let s = 0; s <= S; s++) pts.push(distort(x0 + (s / S) * sq, y0));
      for (let s = 0; s <= S; s++) pts.push(distort(x0 + sq, y0 + (s / S) * sq));
      for (let s = 0; s <= S; s++) pts.push(distort(x0 + sq - (s / S) * sq, y0 + sq));
      for (let s = 0; s <= S; s++) pts.push(distort(x0, y0 + sq - (s / S) * sq));
      return pts;
    };
    for (let i = 0; i < n; i++) for (let j = 0; j < rows; j++) {
      const pts = quad(i, j);
      ctx.beginPath(); pts.forEach((q, k) => (k ? ctx.lineTo(v.X(q[0]), v.Y(q[1])) : ctx.moveTo(v.X(q[0]), v.Y(q[1]))));
      ctx.closePath();
      ctx.fillStyle = (i + j) % 2 ? c.fg : c.card; ctx.globalAlpha = (i + j) % 2 ? 0.85 : 1; ctx.fill(); ctx.globalAlpha = 1;
    }
    if (w.p.ideal) {
      for (let i = 0; i <= n; i++) KB.path(ctx, v, [[-XM + i * sq, -YM], [-XM + i * sq, YM]], c.line, 1, [4, 3]);
      for (let j = 0; j <= rows; j++) KB.path(ctx, v, [[-XM, -YM + j * sq], [XM, -YM + j * sq]], c.line, 1, [4, 3]);
    }
    // corner displacement
    const [cx, cy] = distort(XM, YM);
    const shift = Math.hypot(cx - XM, cy - YM) * f;
    KB.path(ctx, v, [[XM, YM], [cx, cy]], c.red, 2);
    KB.dot(ctx, v, cx, cy, 3.5, c.red);
    const { k1 } = w.p;
    const kind = Math.abs(k1) < 0.01 && Math.abs(w.p.k2) < 0.01 ? "almost no radial distortion"
      : k1 < 0 ? "barrel (straight lines bow outwards, typical of wide-angle lenses)" : "pincushion (lines bow inwards, typical of telephoto lenses)";
    w.say(`<span style="color:${c.line}">- -</span> where an ideal pinhole camera would see the grid &nbsp; ` +
      `<span style="color:${c.red}">━</span> corner pixel moves <b>${shift.toFixed(0)} px</b> (f = ${f} px, 960 × 720 image)<br>` +
      `Radial: ${kind}. Tangential terms p1, p2 come from a lens that is not perfectly parallel to the sensor.`);
  }
});

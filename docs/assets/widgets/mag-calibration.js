/* Compass calibration: hard iron (offset) and soft iron (stretch and skew) distort the circle of readings.
 *   m_raw = A m_true + b          heading ψ = atan2(-m_y, m_x)   (sensor held level)
 *   simple fix: b̂ = (max + min)/2,  scale by (max - min)/2 per axis
 * Usage: <div class="kb-widget" data-widget="mag-calibration"></div>
 */
KB.register("mag-calibration", (el) => {
  const w = KB.ui(el, {
    height: 320,
    controls: [
      { k: "bx", label: "Hard iron offset x [µT]", min: -40, max: 40, step: 1, value: 18 },
      { k: "by", label: "Hard iron offset y [µT]", min: -40, max: 40, step: 1, value: -10 },
      { k: "sx", label: "Soft iron stretch x [%]", min: -40, max: 40, step: 1, value: 20 },
      { k: "sk", label: "Soft iron skew [%]", min: -30, max: 30, step: 1, value: 8 },
      { k: "cal", label: "Apply min/max calibration", check: true, value: false },
    ],
  }, draw);
  const B = 30;           // horizontal field strength in µT (varies 20-40 µT over the Earth)

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const A = [[1 + w.p.sx / 100, w.p.sk / 100], [w.p.sk / 100, 1]];
    const raw = [];
    for (let d = 0; d < 360; d += 3) {
      const t = (d * Math.PI) / 180, mx = B * Math.cos(t), my = -B * Math.sin(t);  // field seen as the robot turns
      raw.push([d, A[0][0] * mx + A[0][1] * my + w.p.bx, A[1][0] * mx + A[1][1] * my + w.p.by]);
    }
    const xs = raw.map((q) => q[1]), ys = raw.map((q) => q[2]);
    const ox = (Math.max(...xs) + Math.min(...xs)) / 2, oy = (Math.max(...ys) + Math.min(...ys)) / 2;
    const kx = (Math.max(...xs) - Math.min(...xs)) / 2, ky = (Math.max(...ys) - Math.min(...ys)) / 2, km = (kx + ky) / 2;
    const pts = raw.map(([d, x, y]) => (w.p.cal ? [d, ((x - ox) / kx) * km, ((y - oy) / ky) * km] : [d, x, y]));
    // left: scatter
    const side = Math.min(H - 20, W * 0.45), L = 85;
    const v = KB.view({ x: 10, y: 10, w: side, h: side }, [-L, L], [-L, L], true);
    ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
    KB.path(ctx, v, [[-L, 0], [L, 0]], c.grid, 1); KB.path(ctx, v, [[0, -L], [0, L]], c.grid, 1);
    ctx.beginPath(); ctx.arc(v.X(0), v.Y(0), B * v.s, 0, 2 * Math.PI); ctx.setLineDash([4, 4]); ctx.strokeStyle = c.faint; ctx.stroke(); ctx.setLineDash([]);
    pts.forEach(([, x, y]) => KB.dot(ctx, v, x, y, 2.5, w.p.cal ? c.green : c.line));
    ctx.fillStyle = c.muted; ctx.fillText("m_x [µT] →", v.X(L) - 60, v.Y(0) - 4); ctx.fillText("m_y", v.X(0) + 4, v.Y(L) + 10);
    // right: heading error
    const err = pts.map(([d, x, y]) => { const h = (Math.atan2(-y, x) * 180) / Math.PI; return [d, ((h - d + 540) % 360) - 180]; });
    const emax = Math.max(5, ...err.map((q) => Math.abs(q[1]))) * 1.1;
    const va = KB.axes(g, [0, 360], [-emax, emax], { left: side + 60, xlabel: "true heading [°]", ylabel: "heading error [°]", xstep: 90 });
    KB.path(ctx, va, err, w.p.cal ? c.green : c.line, 2);
    const worst = Math.max(...err.map((q) => Math.abs(q[1])));
    w.say(`<span style="color:${c.faint}">- -</span> what a perfect compass sees while turning: a circle centred on zero. ` +
      `Worst heading error <b>${worst.toFixed(1)}°</b>.<br>` +
      (w.p.cal ? `Min/max calibration removes the offset and the axis stretch; the skew is left over because it is not along an axis (a full ellipsoid fit fixes it).`
        : `Hard iron shifts the circle, soft iron squashes and tilts it. Tick the box to calibrate.`));
  }
});

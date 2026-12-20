/* A spinning 2D lidar in a room: angular resolution, range noise and maximum range.
 *   range from time of flight  r = c Δt / 2
 *   spacing between neighbouring points on a surface at range r:  s ≈ r Δθ   (more if the surface is slanted)
 * Usage: <div class="kb-widget" data-widget="lidar-scan"></div>
 */
KB.register("lidar-scan", (el) => {
  const w = KB.ui(el, {
    height: 340,
    caption: "Click anywhere to move the lidar.",
    controls: [
      { k: "res", label: "Angular resolution Δθ [°]", min: 0.1, max: 5, step: 0.1, value: 1 },
      { k: "sig", label: "Range noise σ [cm]", min: 0, max: 20, step: 0.5, value: 2 },
      { k: "rmax", label: "Max range [m]", min: 2, max: 30, step: 0.5, value: 12 },
      { k: "seed", button: "New noise" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 2, pos = [3, 3], view = null;
  // walls and boxes as line segments, metres
  const segs = [];
  const box = (x0, y0, x1, y1) => segs.push([x0, y0, x1, y0], [x1, y0, x1, y1], [x1, y1, x0, y1], [x0, y1, x0, y0]);
  box(0, 0, 20, 10);
  box(6, 2, 7, 3.2); box(11, 6, 13.5, 7); box(16, 1.5, 17, 4);
  segs.push([3, 7, 8, 8.5], [14, 3, 15.5, 2]);
  const C = 299792458;

  function cast(ox, oy, a) {
    const dx = Math.cos(a), dy = Math.sin(a);
    let best = Infinity, bn = null;
    for (const [x1, y1, x2, y2] of segs) {
      const ex = x2 - x1, ey = y2 - y1, den = dx * ey - dy * ex;
      if (Math.abs(den) < 1e-12) continue;
      const t = ((x1 - ox) * ey - (y1 - oy) * ex) / den, u = ((x1 - ox) * dy - (y1 - oy) * dx) / den;
      if (t > 1e-6 && u >= 0 && u <= 1 && t < best) { best = t; bn = [ey, -ex]; }
    }
    return [best, bn];
  }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    view = KB.view({ x: 10, y: 10, w: g.W - 20, h: g.H - 20 }, [-0.3, 20.3], [-0.3, 10.3], true);
    const v = view, r = KB.rng(seed);
    segs.forEach(([a, b, cc, d]) => KB.path(ctx, v, [[a, b], [cc, d]], c.faint, 2));
    ctx.strokeStyle = c.line; ctx.globalAlpha = 0.25; ctx.setLineDash([3, 4]); ctx.beginPath();
    ctx.arc(v.X(pos[0]), v.Y(pos[1]), w.p.rmax * v.s, 0, 2 * Math.PI); ctx.stroke(); ctx.setLineDash([]); ctx.globalAlpha = 1;
    const step = (w.p.res * Math.PI) / 180;
    let n = 0, far = 0;
    for (let a = 0; a < 2 * Math.PI - 1e-9; a += step) {
      const [d] = cast(pos[0], pos[1], a);
      if (d > w.p.rmax) continue;
      const m = d + (w.p.sig / 100) * r.normal();
      const x = pos[0] + m * Math.cos(a), y = pos[1] + m * Math.sin(a);
      KB.dot(ctx, v, x, y, 2, c.red); n++; far = Math.max(far, d);
    }
    KB.dot(ctx, v, pos[0], pos[1], 6, c.line);
    const s10 = 10 * step;
    w.say(`${n} points per turn (${Math.round(360 / w.p.res)} beams). Gap between points on a wall: <b>${(step * 100).toFixed(1)} cm at 1 m</b>, ` +
      `<b>${(s10 * 100).toFixed(0)} cm at 10 m</b>. A thin pole narrower than that gap can slip between beams.<br>` +
      `Measuring ${w.p.sig} cm of range means timing the light's round trip to ${((2 * w.p.sig) / 100 / C * 1e12).toFixed(0)} ps.`);
  }

  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down" || kind === "drag") { pos = [Math.min(19.8, Math.max(0.2, x)), Math.min(9.8, Math.max(0.2, y))]; draw(); }
  });
  w.canvas.classList.add("kb-draggable");
});

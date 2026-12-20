/* An ultrasonic range sensor: a wide cone, the first echo wins, and smooth walls at a slant reflect away.
 *   r = c Δt / 2,   c ≈ 331.3 + 0.606 T  [m/s, T in °C]
 * Drag the round obstacle. The sensor sits at the left and can be turned.
 * Usage: <div class="kb-widget" data-widget="ultrasonic-beam"></div>
 */
KB.register("ultrasonic-beam", (el) => {
  const w = KB.ui(el, {
    height: 320,
    caption: "Drag the round obstacle.",
    controls: [
      { k: "beam", label: "Beam width (full angle) [°]", min: 5, max: 70, step: 1, value: 30 },
      { k: "aim", label: "Sensor aim [°]", min: -40, max: 40, step: 1, value: 0 },
      { k: "Tr", label: "Air temperature [°C]", min: -20, max: 45, step: 1, value: 35 },
      { k: "Ta", label: "Temperature the code assumes [°C]", min: -20, max: 45, step: 1, value: 20 },
    ],
  }, draw);
  let obs = [2.2, 0.6], view = null;
  const S = [0, 0], R = 0.15;
  // a smooth wall at a slant, as a segment
  const wall = [[3.0, -1.6], [4.2, 1.6]];
  const c0 = (T) => 331.3 + 0.606 * T;

  function hit(a) {
    const dx = Math.cos(a), dy = Math.sin(a);
    let best = { d: Infinity };
    // obstacle (a round post scatters sound back from anywhere on it)
    const ox = obs[0] - S[0], oy = obs[1] - S[1], b = ox * dx + oy * dy, cc = ox * ox + oy * oy - R * R, disc = b * b - cc;
    if (disc >= 0 && b - Math.sqrt(disc) > 0) best = { d: b - Math.sqrt(disc), kind: "post" };
    // wall: only echoes if the ray meets it close to perpendicular (specular)
    const [[x1, y1], [x2, y2]] = wall, ex = x2 - x1, ey = y2 - y1, den = dx * ey - dy * ex;
    if (Math.abs(den) > 1e-9) {
      const t = ((x1 - S[0]) * ey - (y1 - S[1]) * ex) / den, u = ((x1 - S[0]) * dy - (y1 - S[1]) * dx) / den;
      if (t > 0 && u >= 0 && u <= 1 && t < best.d) {
        const nl = Math.hypot(ex, ey), inc = Math.abs((dx * ey - dy * ex) / nl);  // cos of incidence angle
        best = { d: t, kind: inc > Math.cos((12 * Math.PI) / 180) ? "wall" : "miss" };
      }
    }
    return best;
  }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    view = KB.view({ x: 10, y: 10, w: g.W - 20, h: g.H - 20 }, [-0.3, 5], [-2, 2], true);
    const v = view, aim = (w.p.aim * Math.PI) / 180, half = (w.p.beam * Math.PI) / 360;
    // cone
    ctx.fillStyle = c.line; ctx.globalAlpha = 0.1; ctx.beginPath(); ctx.moveTo(v.X(0), v.Y(0));
    ctx.arc(v.X(0), v.Y(0), 4.8 * v.s, -(aim + half), -(aim - half)); ctx.closePath(); ctx.fill(); ctx.globalAlpha = 1;
    KB.path(ctx, v, wall, c.faint, 4);
    KB.dot(ctx, v, obs[0], obs[1], R * v.s, c.acc);
    // first echo inside the cone
    let first = { d: Infinity };
    for (let a = aim - half; a <= aim + half + 1e-9; a += 0.002) { const h = hit(a); if (h.kind && h.kind !== "miss" && h.d < first.d) first = { ...h, a }; }
    KB.dot(ctx, v, 0, 0, 6, c.line);
    KB.path(ctx, v, [[0, 0], [4.8 * Math.cos(aim), 4.8 * Math.sin(aim)]], c.line, 1, [4, 4]);
    if (isFinite(first.d)) {
      KB.path(ctx, v, [[0, 0], [first.d * Math.cos(first.a), first.d * Math.sin(first.a)]], c.red, 2);
      ctx.strokeStyle = c.red; ctx.setLineDash([3, 3]); ctx.beginPath();
      ctx.arc(v.X(0), v.Y(0), first.d * v.s, -(aim + half), -(aim - half)); ctx.stroke(); ctx.setLineDash([]);
    }
    const dt = isFinite(first.d) ? (2 * first.d) / c0(w.p.Tr) : null;
    const rep = dt ? (c0(w.p.Ta) * dt) / 2 : null;
    w.say(dt
      ? `First echo from the <b>${first.kind}</b> at ${first.d.toFixed(2)} m, ${Math.abs(((first.a - aim) * 180) / Math.PI).toFixed(0)}° off the aim line. ` +
        `Round trip ${(dt * 1000).toFixed(2)} ms. Sensor reports <b>${rep.toFixed(2)} m</b> (assuming ${w.p.Ta} °C; error ${((rep - first.d) * 100).toFixed(1)} cm).<br>` +
        `The sensor only knows <i>how far</i>, not <i>where in the cone</i> (red arc). A smooth wall at a slant bounces the sound away and is invisible.`
      : `No echo: nothing in the cone sends sound back. The slanted wall reflects it away like a mirror.`);
  }

  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down" || kind === "drag") { obs = [Math.max(0.4, Math.min(4.8, x)), Math.max(-1.8, Math.min(1.8, y))]; draw(); }
  });
  w.canvas.classList.add("kb-draggable");
});

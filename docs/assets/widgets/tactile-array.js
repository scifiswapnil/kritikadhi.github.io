/* A tactile skin: a grid of pressure cells (taxels) under an object pressed onto it.
 *   total force  F = Σ p_i A          centre of pressure  CoP = Σ p_i x_i / Σ p_i
 * Drag on the pad to move the contact.
 * Usage: <div class="kb-widget" data-widget="tactile-array"></div>
 */
KB.register("tactile-array", (el) => {
  const w = KB.ui(el, {
    height: 320,
    caption: "Drag on the pad to move the object.",
    controls: [
      { k: "pitch", label: "Taxel spacing [mm]", min: 1, max: 8, step: 0.5, value: 3 },
      { k: "shape", label: "Object", options: ["Fingertip (round)", "Edge", "Two pins 5 mm apart"], value: "Fingertip (round)" },
      { k: "F", label: "Press force [N]", min: 0.2, max: 10, step: 0.1, value: 3 },
      { k: "noise", label: "Taxel noise [%]", min: 0, max: 20, step: 1, value: 3 },
    ],
  }, draw);
  const PAD = 24;                 // mm square pad
  let pos = [12, 12], view = null;

  function pressure(x, y) {
    const dx = x - pos[0], dy = y - pos[1];
    if (w.p.shape.startsWith("Fingertip")) return Math.max(0, 1 - (dx * dx + dy * dy) / 16);        // 4 mm radius, Hertz-like dome
    if (w.p.shape === "Edge") return Math.abs(dx * 0.8 - dy * 0.6) < 0.6 && Math.abs(dx * 0.6 + dy * 0.8) < 8 ? 1 : 0;
    const p = (ax) => Math.exp(-((x - ax) ** 2 + dy * dy) / 0.5);
    return p(pos[0] - 2.5) + p(pos[0] + 2.5);
  }

  function draw() {
    const g = w.frame(), { ctx, c, W, H } = g;
    const side = Math.min(H - 20, W * 0.6);
    view = KB.view({ x: 10, y: 10, w: side, h: side }, [0, PAD], [0, PAD], true);
    const v = view, n = Math.floor(PAD / w.p.pitch), off = (PAD - (n - 1) * w.p.pitch) / 2;
    const r = KB.rng(Math.round(pos[0] * 100 + pos[1]));
    // sample each taxel over its area (it averages what lands on it)
    const cells = [];
    let sum = 0, sx = 0, sy = 0;
    for (let i = 0; i < n; i++) for (let j = 0; j < n; j++) {
      const cx = off + i * w.p.pitch, cy = off + j * w.p.pitch;
      let s = 0; const K = 4;
      for (let a = 0; a < K; a++) for (let b = 0; b < K; b++) s += pressure(cx + ((a + 0.5) / K - 0.5) * w.p.pitch, cy + ((b + 0.5) / K - 0.5) * w.p.pitch);
      s /= K * K;
      cells.push([cx, cy, s]); sum += s; sx += s * cx; sy += s * cy;
    }
    const scale = sum > 0 ? w.p.F / sum : 0;
    const vals = cells.map(([x, y, s]) => [x, y, Math.max(0, s * scale + (w.p.noise / 100) * (w.p.F / Math.max(4, n)) * r.normal())]);
    const vmax = Math.max(1e-6, ...vals.map((q) => q[2]));
    ctx.fillStyle = c.card; ctx.fillRect(v.X(0), v.Y(PAD), side, side);
    const cs = w.p.pitch * v.s * 0.9;
    vals.forEach(([x, y, p]) => {
      ctx.fillStyle = c.line; ctx.globalAlpha = 0.08 + 0.92 * (p / vmax);
      ctx.fillRect(v.X(x) - cs / 2, v.Y(y) - cs / 2, cs, cs);
    });
    ctx.globalAlpha = 1; ctx.strokeStyle = c.faint; ctx.strokeRect(v.X(0), v.Y(PAD), side, side);
    let ms = 0, mx = 0, my = 0; vals.forEach(([x, y, p]) => { ms += p; mx += p * x; my += p * y; });
    if (ms > 0) { KB.dot(ctx, v, mx / ms, my / ms, 5, c.red); }
    // info
    const x0 = side + 30;
    ctx.fillStyle = c.fg; ctx.font = "12px Inter, sans-serif";
    ctx.fillText(`${n} × ${n} = ${n * n} taxels`, x0, 30);
    ctx.fillText(`measured force ${ms.toFixed(2)} N`, x0, 52);
    ctx.fillText(`centre of pressure (red)`, x0, 74);
    ctx.fillText(`(${(mx / ms).toFixed(1)}, ${(my / ms).toFixed(1)}) mm`, x0, 92);
    ctx.font = "11px Inter, sans-serif";
    const resolved = w.p.shape.startsWith("Two") ? (w.p.pitch < 2.5 ? "the two pins show as two blobs" : "the two pins blur into one blob") : "";
    w.say(`Spacing ${w.p.pitch} mm: features smaller than about twice the spacing blur together${resolved ? ` (${resolved})` : ""}. ` +
      `The centre of pressure is found far more finely than the spacing, because it averages many taxels. A human fingertip resolves about 1–2 mm.`);
  }

  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down" || kind === "drag") { pos = [Math.min(PAD - 1, Math.max(1, x)), Math.min(PAD - 1, Math.max(1, y))]; draw(); }
  });
  w.canvas.classList.add("kb-draggable");
});

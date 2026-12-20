/* Stereo depth from disparity.
 *   Z = f B / d          (d = x_left - x_right in pixels)
 *   δZ ≈ Z² δd / (f B)    (depth error grows with the square of distance)
 * Left: top view of two cameras and a point. Right: depth error against distance.
 * Usage: <div class="kb-widget" data-widget="stereo-depth"></div>
 */
KB.register("stereo-depth", (el) => {
  const w = KB.ui(el, {
    height: 320,
    controls: [
      { k: "B", label: "Baseline B [cm]", min: 2, max: 50, step: 1, value: 12 },
      { k: "f", label: "Focal length f [px]", min: 200, max: 2000, step: 10, value: 700 },
      { k: "dd", label: "Disparity error δd [px]", min: 0.05, max: 2, step: 0.05, value: 0.25 },
      { k: "Z", label: "Point depth Z [m]", min: 0.3, max: 20, step: 0.1, value: 4 },
    ],
  }, draw);

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const B = w.p.B / 100, f = w.p.f, Z = w.p.Z, dd = w.p.dd;
    const d = (f * B) / Z, dZ = (Z * Z * dd) / (f * B);
    const split = Math.floor(W * 0.42);
    // ---- left: top-down geometry (x across, z forward). Exaggerate x so the baseline is visible.
    const zMax = Math.max(Z * 1.15, 1);
    const xs = B * 1.6;                      // sideways scale is exaggerated so the baseline shows
    const v = KB.view({ x: 10, y: 10, w: split - 20, h: H - 20 }, [-xs, xs], [-0.08 * zMax, zMax], false);
    const camL = [-B / 2, 0], camR = [B / 2, 0], P = [0.15 * xs, Z];
    // depth uncertainty along the ray
    ctx.fillStyle = c.amber; ctx.globalAlpha = 0.3;
    ctx.fillRect(v.X(P[0]) - 10, v.Y(Z + dZ), 20, Math.max(2, v.Y(Z - dZ) - v.Y(Z + dZ))); ctx.globalAlpha = 1;
    KB.path(ctx, v, [camL, P], c.line, 1.5);
    KB.path(ctx, v, [camR, P], c.acc, 1.5);
    KB.path(ctx, v, [camL, camR], c.fg, 2);
    KB.dot(ctx, v, camL[0], 0, 4, c.line); KB.dot(ctx, v, camR[0], 0, 4, c.acc);
    KB.dot(ctx, v, P[0], P[1], 4.5, c.red);
    ctx.fillStyle = c.muted;
    ctx.fillText(`B = ${w.p.B} cm`, v.X(0) - 24, v.Y(0) + 16);
    ctx.fillText(`Z = ${Z.toFixed(1)} m ± ${(dZ * 100).toFixed(1)} cm`, v.X(P[0]) + 12, v.Y(P[1]) + 4);
    ctx.fillText("left", v.X(camL[0]) - 26, v.Y(0) + 4); ctx.fillText("top view, sideways scale stretched", 14, 22); ctx.fillText("right", v.X(camR[0]) + 6, v.Y(0) + 4);
    // ---- right: depth error vs distance
    const zR = 20, pts = [];
    for (let z = 0.3; z <= zR; z += 0.1) pts.push([z, (z * z * dd) / (f * B)]);
    const yTop = Math.min(Math.max(...pts.map((q) => q[1])), 5);
    const va = KB.axes(g, [0, zR], [0, yTop * 1.05], { left: split + 40, xlabel: "distance Z [m]", ylabel: "depth error δZ [m]" });
    ctx.save(); ctx.beginPath(); ctx.rect(va.box.x, va.box.y, va.box.w, va.box.h); ctx.clip();
    KB.path(ctx, va, pts.map(([z]) => [z, 0.1 * z]), c.faint, 1, [4, 4]);
    KB.path(ctx, va, pts, c.line, 2.4);
    ctx.restore();
    KB.dot(ctx, va, Z, Math.min(dZ, yTop * 1.05), 4.5, c.red);
    const z10 = (0.1 * f * B) / dd;   // where error reaches 10% of range
    w.say(`At Z = ${Z.toFixed(1)} m the disparity is <b>d = ${d.toFixed(1)} px</b>; an error of ${dd} px in d gives ` +
      `<b>δZ ≈ ${(dZ * 100).toFixed(1)} cm</b>. &nbsp; <span style="color:${c.faint}">- -</span> 10% of range: crossed at Z ≈ <b>${z10.toFixed(1)} m</b>.<br>` +
      `Double the baseline or the focal length and the error halves at every distance; double the distance and it quadruples.`);
  }
});

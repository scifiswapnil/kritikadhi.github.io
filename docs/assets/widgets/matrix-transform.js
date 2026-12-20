/* A 2x2 matrix as a machine that moves the plane.
 *   y = A x,   A = [[a, b], [c, d]]
 * Draws the transformed grid, the images of the basis vectors (the columns of A), the unit circle mapped to
 * an ellipse (its axes are the singular values and vectors), real eigenvectors, and the signed area det(A).
 */
KB.register("matrix-transform", (el) => {
  const presets = {
    "Custom": null,
    "Identity": [1, 0, 0, 1],
    "Rotate 30°": [Math.cos(Math.PI / 6), -Math.sin(Math.PI / 6), Math.sin(Math.PI / 6), Math.cos(Math.PI / 6)],
    "Scale x2, y0.5": [2, 0, 0, 0.5],
    "Shear": [1, 1, 0, 1],
    "Reflect across y": [-1, 0, 0, 1],
    "Project onto x": [1, 0, 0, 0],
    "Covariance-like (symmetric)": [1.6, 0.6, 0.6, 0.8],
  };
  const w = KB.ui(el, {
    height: 340,
    caption: "Each slider is one entry of A. The first column (a, c) is where the x-axis arrow lands; the second (b, d) is where the y-axis arrow lands.",
    controls: [
      { k: "preset", label: "Preset", options: Object.keys(presets), value: "Shear" },
      { k: "a", label: "a", min: -2, max: 2, step: 0.05, value: 1 },
      { k: "b", label: "b", min: -2, max: 2, step: 0.05, value: 1 },
      { k: "c", label: "c", min: -2, max: 2, step: 0.05, value: 0 },
      { k: "d", label: "d", min: -2, max: 2, step: 0.05, value: 1 },
      { k: "eig", check: true, label: "Eigenvectors", value: true },
      { k: "svd", check: true, label: "Circle → ellipse (SVD)", value: true },
    ],
    onChange(k, v) {
      if (k === "preset" && presets[v]) { const [a, b, c, d] = presets[v]; w.set("a", a); w.set("b", b); w.set("c", c); w.set("d", d); }
      else if ("abcd".includes(k)) w.set("preset", "Custom");
      draw();
    },
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const { a, b, c: cc, d } = w.p;
    const v = KB.view({ x: 8, y: 8, w: W - 16, h: H - 16 }, [-3.2, 3.2], [-3.2, 3.2], true);
    const T = (x, y) => [a * x + b * y, cc * x + d * y];
    // original grid, faint
    ctx.lineWidth = 1; ctx.strokeStyle = c.grid;
    for (let k = -3; k <= 3; k++) { KB.path(ctx, v, [[k, -3], [k, 3]], c.grid, 1); KB.path(ctx, v, [[-3, k], [3, k]], c.grid, 1); }
    // transformed grid
    for (let k = -3; k <= 3; k++) {
      KB.path(ctx, v, [T(k, -3), T(k, 3)], k === 0 ? c.muted : c.faint, k === 0 ? 1.5 : 1);
      KB.path(ctx, v, [T(-3, k), T(3, k)], k === 0 ? c.muted : c.faint, k === 0 ? 1.5 : 1);
    }
    // unit square -> parallelogram (area = |det|)
    const det = a * d - b * cc;
    const sq = [[0, 0], [1, 0], [1, 1], [0, 1]].map((p) => T(...p));
    ctx.beginPath(); sq.forEach((p, i) => (i ? ctx.lineTo(v.X(p[0]), v.Y(p[1])) : ctx.moveTo(v.X(p[0]), v.Y(p[1])))); ctx.closePath();
    ctx.globalAlpha = 0.18; ctx.fillStyle = det >= 0 ? c.line : c.red; ctx.fill(); ctx.globalAlpha = 1;
    // SVD: unit circle -> ellipse
    let s1 = 0, s2 = 0;
    {
      const ata = [[a * a + cc * cc, a * b + cc * d], [a * b + cc * d, b * b + d * d]];
      const tr = (ata[0][0] + ata[1][1]) / 2, q = Math.sqrt(Math.max(0, ((ata[0][0] - ata[1][1]) / 2) ** 2 + ata[0][1] ** 2));
      s1 = Math.sqrt(Math.max(0, tr + q)); s2 = Math.sqrt(Math.max(0, tr - q));
      if (w.p.svd) {
        const circ = [], ell = [];
        for (let i = 0; i <= 120; i++) { const t = (i / 120) * 2 * Math.PI; circ.push([Math.cos(t), Math.sin(t)]); ell.push(T(Math.cos(t), Math.sin(t))); }
        KB.path(ctx, v, circ, c.faint, 1, [4, 4]); KB.path(ctx, v, ell, c.acc, 2);
        // principal axes of the ellipse: A v1 with v1 the top right-singular vector
        const th = 0.5 * Math.atan2(2 * ata[0][1], ata[0][0] - ata[1][1]);
        [[Math.cos(th), Math.sin(th)], [-Math.sin(th), Math.cos(th)]].forEach((u) => KB.path(ctx, v, [[0, 0], T(...u)], c.acc, 1.5, [3, 3]));
      }
    }
    // eigenvectors (real ones only)
    const tr = a + d, disc = tr * tr / 4 - det;
    let eigTxt = "complex pair: the matrix rotates every direction, so no real eigenvector";
    if (disc >= -1e-12) {
      const r = Math.sqrt(Math.max(0, disc)), ls = [tr / 2 + r, tr / 2 - r];
      eigTxt = `λ = ${ls.map((l) => l.toFixed(2)).join(", ")}`;
      if (w.p.eig) ls.forEach((l, i) => {
        let ex = b, ey = l - a; if (Math.hypot(ex, ey) < 1e-9) { ex = l - d; ey = cc; } if (Math.hypot(ex, ey) < 1e-9) { ex = i ? 0 : 1; ey = i ? 1 : 0; }
        const n = Math.hypot(ex, ey); ex /= n; ey /= n;
        KB.path(ctx, v, [[-3.2 * ex, -3.2 * ey], [3.2 * ex, 3.2 * ey]], c.amber, 1, [6, 4]);
        KB.path(ctx, v, [[0, 0], [l * ex, l * ey]], c.amber, 3);
      });
    }
    // basis vectors and their images
    const arrow = (x, y, col, lab) => {
      KB.path(ctx, v, [[0, 0], [x, y]], col, 3);
      const ang = Math.atan2(y, x), px = v.X(x), py = v.Y(y);
      ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(px, py);
      ctx.lineTo(px - 9 * Math.cos(ang - 0.4), py + 9 * Math.sin(ang - 0.4)); ctx.lineTo(px - 9 * Math.cos(ang + 0.4), py + 9 * Math.sin(ang + 0.4)); ctx.fill();
      KB.label(ctx, v, x, y, lab, col);
    };
    arrow(a, cc, c.red, "A·x̂ = (a, c)"); arrow(b, d, c.green, "A·ŷ = (b, d)");
    const rank = Math.abs(det) > 1e-9 ? 2 : (Math.abs(a) + Math.abs(b) + Math.abs(cc) + Math.abs(d) > 1e-9 ? 1 : 0);
    w.say(`det A = <b>${det.toFixed(2)}</b> (area of the shaded square${det < 0 ? ", flipped" : ""}) · rank ${rank}${rank < 2 ? " · not invertible: the plane is squashed onto a line or a point" : ""} · ${eigTxt} · singular values σ = ${s1.toFixed(2)}, ${s2.toFixed(2)}${s2 > 1e-9 ? ` · condition number ${(s1 / s2).toFixed(1)}` : ""}`);
  }
});

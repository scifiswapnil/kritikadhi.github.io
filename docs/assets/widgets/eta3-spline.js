/* η³-splines (after PythonRobotics PathPlanning/Eta3SplinePath, Bianco & Piazzi). A 7th-order polynomial segment
 * between two poses whose shape is tuned by η = [η1..η6] and whose end curvatures κ (and their rates) are set
 * exactly, so consecutive segments join with continuous curvature and curvature rate (G³ continuity).
 *   p(u) = Σ_{i=0..7} a_i u^i,  u ∈ [0, 1]       κ(u) = (x' y'' - y' x'') / (x'² + y'²)^{3/2}
 * Coefficients are a direct port of the PythonRobotics Eta3PathSegment.
 * Usage: <div class="kb-widget" data-widget="eta3-spline"></div>
 */
KB.register("eta3-spline", (el) => {
  const w = KB.ui(el, {
    height: 320,
    caption: "Drag the open arrow to move the end pose.",
    controls: [
      { k: "th1", label: "End heading [°]", min: -180, max: 180, step: 5, value: 60 },
      { k: "e12", label: "η1 = η2 (how far the ends pull)", min: 0.5, max: 15, step: 0.1, value: 5 },
      { k: "e34", label: "η3 = -η4 (end acceleration shaping)", min: -30, max: 30, step: 0.5, value: 0 },
      { k: "k0", label: "Start curvature κ0 [1/m]", min: -1, max: 1, step: 0.05, value: 0 },
      { k: "k1", label: "End curvature κ1 [1/m]", min: -1, max: 1, step: 0.05, value: 0 },
    ],
  }, draw);
  let P1 = [5, 3], view = null;
  function eta3Coeffs(P0, P1, eta, kappa) {
    let tmp1, tmp2, tmp3, tmp4, tmp5;
        const ca = Math.cos(P0[2])
        const sa = Math.sin(P0[2])
        const cb = Math.cos(P1[2])
        const sb = Math.sin(P1[2])
        const C = [new Array(8).fill(0), new Array(8).fill(0)];
        C[0][0] = P0[0]
        C[1][0] = P0[1]
        C[0][1] = eta[0] * ca
        C[1][1] = eta[0] * sa
        C[0][2] = 1.0 / 2 * eta[2] *  ca - 1.0 / 2 * eta[0]**2 * kappa[0] * sa
        C[1][2] = 1.0 / 2 * eta[2] *  sa + 1.0 / 2 * eta[0]**2 * kappa[0] * ca
        C[0][3] = 1.0 / 6 * eta[4] * ca - 1.0 / 6 *  (eta[0]**3 * kappa[1] + 3.0 * eta[0] * eta[2] * kappa[0]) * sa
        C[1][3] = 1.0 / 6 * eta[4] * sa + 1.0 / 6 *  (eta[0]**3 * kappa[1] + 3.0 * eta[0] * eta[2] * kappa[0]) * ca
        tmp1 = 35.0 * (P1[0] - P0[0])
        tmp2 = (20.0 * eta[0] + 5 * eta[2] + 2.0 / 3 * eta[4]) * ca
        tmp3 = (5.0 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 * kappa[1]
                + 2.0 * eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (15.0 * eta[1] - 5.0 / 2 * eta[3] + 1.0 / 6 * eta[5]) * cb
        tmp5 = (5.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 *
                kappa[3] - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][4] = tmp1 - tmp2 + tmp3 - tmp4 - tmp5
        tmp1 = 35.0 * (P1[1] - P0[1])
        tmp2 = (20.0 * eta[0] + 5.0 * eta[2] + 2.0 / 3 * eta[4]) * sa
        tmp3 = (5.0 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 * kappa[1]
                + 2.0 * eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = (15.0 * eta[1] - 5.0 / 2 * eta[3] + 1.0 / 6 * eta[5]) * sb
        tmp5 = (5.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 *
                kappa[3] - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][4] = tmp1 - tmp2 - tmp3 - tmp4 + tmp5
        tmp1 = -84.0 * (P1[0] - P0[0])
        tmp2 = (45.0 * eta[0] + 10.0 * eta[2] + eta[4]) * ca
        tmp3 = (10.0 * eta[0] ** 2 * kappa[0] + eta[0] ** 3 * kappa[1] + 3.0 *
                eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (39.0 * eta[1] - 7.0 * eta[3] + 1.0 / 2 * eta[5]) * cb
        tmp5 = + (7.0 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 * kappa[3]
                  - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][5] = tmp1 + tmp2 - tmp3 + tmp4 + tmp5
        tmp1 = -84.0 * (P1[1] - P0[1])
        tmp2 = (45.0 * eta[0] + 10.0 * eta[2] + eta[4]) * sa
        tmp3 = (10.0 * eta[0] ** 2 * kappa[0] + eta[0] ** 3 * kappa[1] + 3.0 *
                eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = (39.0 * eta[1] - 7.0 * eta[3] + 1.0 / 2 * eta[5]) * sb
        tmp5 = - (7.0 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 * kappa[3]
                  - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][5] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
        tmp1 = 70.0 * (P1[0] - P0[0])
        tmp2 = (36.0 * eta[0] + 15.0 / 2 * eta[2] + 2.0 / 3 * eta[4]) * ca
        tmp3 = + (15.0 / 2 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 *
                  kappa[1] + 2.0 * eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (34.0 * eta[1] - 13.0 / 2 * eta[3] + 1.0 / 2 * eta[5]) * cb
        tmp5 = - (13.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 *
                  kappa[3] - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][6] = tmp1 - tmp2 + tmp3 - tmp4 + tmp5
        tmp1 = 70.0 * (P1[1] - P0[1])
        tmp2 = - (36.0 * eta[0] + 15.0 / 2 * eta[2] + 2.0 / 3 * eta[4]) * sa
        tmp3 = - (15.0 / 2 * eta[0] ** 2 * kappa[0] + 2.0 / 3 * eta[0] ** 3 *
                  kappa[1] + 2.0 * eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = - (34.0 * eta[1] - 13.0 / 2 * eta[3] + 1.0 / 2 * eta[5]) * sb
        tmp5 = + (13.0 / 2 * eta[1] ** 2 * kappa[2] - 1.0 / 2 * eta[1] ** 3 *
                  kappa[3] - 3.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][6] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
        tmp1 = -20.0 * (P1[0] - P0[0])
        tmp2 = (10.0 * eta[0] + 2.0 * eta[2] + 1.0 / 6 * eta[4]) * ca
        tmp3 = - (2.0 * eta[0] ** 2 * kappa[0] + 1.0 / 6 * eta[0] ** 3 * kappa[1]
                  + 1.0 / 2 * eta[0] * eta[2] * kappa[0]) * sa
        tmp4 = (10.0 * eta[1] - 2.0 * eta[3] + 1.0 / 6 * eta[5]) * cb
        tmp5 = (2.0 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 * kappa[3]
                - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * sb
        C[0][7] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
        tmp1 = -20.0 * (P1[1] - P0[1])
        tmp2 = (10.0 * eta[0] + 2.0 * eta[2] + 1.0 / 6 * eta[4]) * sa
        tmp3 = (2.0 * eta[0] ** 2 * kappa[0] + 1.0 / 6 * eta[0] ** 3 * kappa[1]
                + 1.0 / 2 * eta[0] * eta[2] * kappa[0]) * ca
        tmp4 = (10.0 * eta[1] - 2.0 * eta[3] + 1.0 / 6 * eta[5]) * sb
        tmp5 = - (2.0 * eta[1] ** 2 * kappa[2] - 1.0 / 6 * eta[1] ** 3 * kappa[3]
                  - 1.0 / 2 * eta[1] * eta[3] * kappa[2]) * cb
        C[1][7] = tmp1 + tmp2 + tmp3 + tmp4 + tmp5
    return C;
  }
  const ev = (C, u, d = 0) => C.map((r) => r.reduce((s, c, i) => {
    if (i < d) return s; let f = 1; for (let j = 0; j < d; j++) f *= i - j; return s + f * c * u ** (i - d); }, 0));

  function draw() {
    const g = w.frame(), { ctx, c, W, H } = g;
    const P0 = [0, 0, 0], end = [P1[0], P1[1], (w.p.th1 * Math.PI) / 180];
    const eta = [w.p.e12, w.p.e12, w.p.e34, -w.p.e34, 0, 0], kappa = [w.p.k0, 0, w.p.k1, 0];
    const C = eta3Coeffs(P0, end, eta, kappa);
    const pts = [], kap = []; let s = 0, prev = null;
    for (let i = 0; i <= 300; i++) { const u = i / 300, p = ev(C, u), d1 = ev(C, u, 1), d2 = ev(C, u, 2);
      if (prev) s += Math.hypot(p[0] - prev[0], p[1] - prev[1]); prev = p;
      pts.push(p); kap.push([s, (d1[0] * d2[1] - d1[1] * d2[0]) / Math.pow(d1[0] ** 2 + d1[1] ** 2, 1.5)]); }
    const split = Math.floor(W * 0.58);
    view = KB.view({ x: 6, y: 6, w: split - 12, h: H - 12 }, [-2, 8], [-3, 6], true);
    const v = view;
    ctx.strokeStyle = c.grid; for (let x = -2; x <= 8; x++) KB.path(ctx, v, [[x, -3], [x, 6]], c.grid, 1); for (let y = -3; y <= 6; y++) KB.path(ctx, v, [[-2, y], [8, y]], c.grid, 1);
    KB.path(ctx, v, pts, c.line, 3);
    KB.pose(ctx, v, 0, 0, 0, c.line, 12); KB.pose(ctx, v, end[0], end[1], end[2], c.acc, 12, false);
    const kmax = Math.max(0.5, ...kap.map((q) => Math.abs(q[1]))) * 1.1;
    const va = KB.axes(g, [0, Math.max(1, s)], [-kmax, kmax], { left: split + 40, xlabel: "arc length s [m]", ylabel: "curvature κ [1/m]" });
    KB.path(ctx, va, kap, c.acc, 2);
    KB.dot(ctx, va, 0, w.p.k0, 4, c.red); KB.dot(ctx, va, s, w.p.k1, 4, c.red);
    w.say(`Length ${s.toFixed(2)} m · peak curvature ${Math.max(...kap.map((q) => Math.abs(q[1]))).toFixed(2)} 1/m (tightest radius ${(1 / Math.max(1e-6, ...kap.map((q) => Math.abs(q[1])))).toFixed(2)} m).<br>` +
      `The curve starts and ends with exactly the curvatures you set (red dots), so another η³ segment can continue it with no jump in steering. ` +
      `η1, η2 work like "speed" at each end: small values make tight corners near the ends, large values bulge out.`);
  }
  KB.pointer(w.canvas, () => view, (kind, x, y) => { if ((kind === "down" || kind === "drag") && x < 8) { P1 = [x, y]; draw(); } });
  w.canvas.classList.add("kb-draggable");
});

/* Dynamic movement primitives (after PythonRobotics PathPlanning/DynamicMovementPrimitives).
 * Each dimension is a spring-damper pulled to the goal g, plus a learned forcing term that fades out:
 *   τ ż = α_z (β_z (g − y) − z) + f(s) (g − y₀),   τ ẏ = z,   τ ṡ = −α_s s
 *   f(s) = Σ ψᵢ(s) wᵢ s / Σ ψᵢ(s),   ψᵢ(s) = exp(−hᵢ (s − cᵢ)²)
 * Learn wᵢ once from a demonstration; then change the goal or the speed and the motion keeps its shape.
 */
KB.register("dmp", (el) => {
  const w = KB.ui(el, {
    height: 330,
    caption: "Drag the red goal. The dashed curve is the demonstration the DMP learned from.",
    controls: [
      { k: "nb", label: "Basis functions", min: 2, max: 50, step: 1, value: 20 },
      { k: "tau", label: "Time scale τ (bigger = slower)", min: 0.3, max: 3, step: 0.05, value: 1 },
      { k: "az", label: "Spring stiffness α_z", min: 5, max: 60, step: 1, value: 25 },
      { k: "push", label: "Push at t = 0.4 s [m/s]", min: -3, max: 3, step: 0.1, value: 0 },
    ],
  }, draw);
  const DEMO = []; for (let k = 0; k <= 200; k++) { const t = k / 200; DEMO.push([t * 4 + 0.6 * Math.sin(3 * Math.PI * t), 2.2 * Math.sin(Math.PI * t) * (1 - t) + 1.5 * t]); }
  let goal = DEMO[DEMO.length - 1].slice(), view, drag = false;
  const AS = 4, DT = 1 / 200;
  function learn(dim, az, bz, nb) {
    const y = DEMO.map((p) => p[dim]), n = y.length, y0 = y[0], g = y[n - 1];
    const yd = y.map((v, i) => (y[Math.min(n - 1, i + 1)] - y[Math.max(0, i - 1)]) / ((Math.min(n - 1, i + 1) - Math.max(0, i - 1)) * DT));
    const ydd = yd.map((v, i) => (yd[Math.min(n - 1, i + 1)] - yd[Math.max(0, i - 1)]) / ((Math.min(n - 1, i + 1) - Math.max(0, i - 1)) * DT));
    const c = [], h = []; for (let i = 0; i < nb; i++) { c.push(Math.exp(-AS * (i / (nb - 1)))); }
    for (let i = 0; i < nb; i++) h.push(1 / ((c[Math.min(nb - 1, i + 1)] - c[i]) ** 2 || (c[i] - c[i - 1]) ** 2));
    const wts = c.map((ci, i) => { let num = 0, den = 0;
      for (let k = 0; k < n; k++) { const s = Math.exp(-AS * k * DT), psi = Math.exp(-h[i] * (s - ci) ** 2), ft = (ydd[k] - az * (bz * (g - y[k]) - yd[k])) / (g - y0 || 1e-6); num += s * psi * ft; den += s * s * psi; }
      return num / (den || 1e-9); });
    return { c, h, wts, y0 };
  }
  function rollout(dim, P, g, az, bz, tau) {
    let y = P.y0, z = 0, s = 1; const out = [], fs = [];
    for (let k = 0; k <= 1.6 * tau / DT; k++) {
      let num = 0, den = 0; P.c.forEach((ci, i) => { const psi = Math.exp(-P.h[i] * (s - ci) ** 2); num += psi * P.wts[i]; den += psi; });
      const f = (num / (den || 1e-9)) * s;
      if (dim === 1 && Math.abs(k * DT - 0.4) < DT / 2) z += w.p.push * tau;   // a shove mid-motion
      const zd = (az * (bz * (g - y) - z) + f * (g - P.y0)) / tau, yd = z / tau;
      z += zd * DT; y += yd * DT; s += (-AS * s / tau) * DT;
      out.push(y); fs.push(f);
    }
    return { out, fs };
  }
  function draw() {
    const gr = w.frame(), { ctx, W, H, c } = gr, az = w.p.az, bz = az / 4;
    view = KB.axes(gr, [-1, 7], [-1.5, 4], { equal: true, nolabels: true, width: W * 0.72 });
    KB.path(ctx, view, DEMO, c.faint, 2, [6, 4]);
    const Px = learn(0, az, bz, w.p.nb), Py = learn(1, az, bz, w.p.nb);
    const rx = rollout(0, Px, goal[0], az, bz, w.p.tau), ry = rollout(1, Py, goal[1], az, bz, w.p.tau);
    const pts = rx.out.map((x, i) => [x, ry.out[i]]);
    KB.path(ctx, view, pts, c.line, 3);
    KB.dot(ctx, view, DEMO[0][0], DEMO[0][1], 6, c.green); KB.dot(ctx, view, goal[0], goal[1], 7, c.red);
    // forcing term inset
    const x0 = W * 0.75, fv = KB.view({ x: x0, y: 24, w: W - x0 - 10, h: H - 60 }, [0, rx.fs.length * DT], [Math.min(...rx.fs, ...ry.fs), Math.max(...rx.fs, ...ry.fs)]);
    ctx.strokeStyle = c.grid; ctx.strokeRect(fv.box.x, fv.box.y, fv.box.w, fv.box.h);
    KB.path(ctx, fv, rx.fs.map((f, i) => [i * DT, f]), c.acc, 1.6); KB.path(ctx, fv, ry.fs.map((f, i) => [i * DT, f]), c.amber, 1.6);
    ctx.fillStyle = c.muted; ctx.fillText("forcing terms f_x, f_y vs t", fv.box.x, 14);
    const end = pts[pts.length - 1];
    w.say(`<b>- -</b> demonstration &nbsp; <span style="color:${c.line}">━</span> DMP reproduction · duration ≈ ${(w.p.tau).toFixed(2)} s · ` +
      `ends ${Math.hypot(end[0] - goal[0], end[1] - goal[1]).toFixed(3)} m from the goal · <span style="color:${c.acc}">━</span> f_x <span style="color:${c.amber}">━</span> f_y fade to zero, so the spring always wins at the end`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") drag = Math.hypot(x - goal[0], y - goal[1]) < 0.6;
    else if (kind === "drag" && drag) { goal = [x, y]; draw(); }
    else if (kind === "up") drag = false;
  });
});

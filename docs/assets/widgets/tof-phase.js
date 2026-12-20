/* Indirect time of flight: distance from the phase of modulated light, and why it wraps.
 *   d = c φ / (4π f)      unambiguous range  R = c / (2 f)      σ_d = c σ_φ / (4π f)
 * Two frequencies unwrap each other out to c / (2 gcd(f1, f2)).
 * Usage: <div class="kb-widget" data-widget="tof-phase"></div>
 */
KB.register("tof-phase", (el) => {
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "f1", label: "Modulation f1 [MHz]", min: 10, max: 200, step: 5, value: 100 },
      { k: "f2", label: "Modulation f2 [MHz]", min: 10, max: 200, step: 5, value: 80 },
      { k: "sp", label: "Phase noise σφ [°]", min: 0, max: 10, step: 0.5, value: 2 },
      { k: "d", label: "True distance [m]", min: 0.1, max: 12, step: 0.05, value: 4.2 },
    ],
  }, draw);
  const C = 299792458, DMAX = 12;
  const gcd = (a, b) => (b ? gcd(b, a % b) : a);

  function unwrap(m1, m2, R1, R2, Rall) {
    let best = Infinity, out = m1;
    for (let k1 = 0; k1 * R1 < Rall + R1; k1++) for (let k2 = 0; k2 * R2 < Rall + R2; k2++) {
      const a = m1 + k1 * R1, b = m2 + k2 * R2;
      if (Math.abs(a - b) < best) { best = Math.abs(a - b); out = (a + b) / 2; }
    }
    return out;
  }

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const f1 = w.p.f1 * 1e6, f2 = w.p.f2 * 1e6;
    const R1 = C / (2 * f1), R2 = C / (2 * f2), Rall = C / (2 * gcd(w.p.f1, w.p.f2) * 1e6);
    const v = KB.axes(g, [0, DMAX], [0, DMAX], { xlabel: "true distance [m]", ylabel: "reported distance [m]" });
    const saw = (R) => { const p = []; for (let d = 0; d <= DMAX; d += 0.01) p.push([d, d % R]); return p; };
    const split = (pts) => { const segs = [[]]; pts.forEach((q, i) => { if (i && q[1] < pts[i - 1][1]) segs.push([]); segs[segs.length - 1].push(q); }); return segs; };
    split(saw(R1)).forEach((s) => KB.path(ctx, v, s, c.line, 1.8));
    split(saw(R2)).forEach((s) => KB.path(ctx, v, s, c.acc, 1.4, [5, 3]));
    const u = []; for (let d = 0; d <= DMAX; d += 0.01) u.push([d, d % Rall]);
    split(u).forEach((s) => KB.path(ctx, v, s, c.green, 1, [2, 3]));
    // noisy measurement at the chosen distance
    const r = KB.rng(7), sp = (w.p.sp * Math.PI) / 180;
    const meas = [];
    for (let i = 0; i < 40; i++) {
      const m1 = ((w.p.d + (C / (4 * Math.PI * f1)) * sp * r.normal()) % R1 + R1) % R1;
      const m2 = ((w.p.d + (C / (4 * Math.PI * f2)) * sp * r.normal()) % R2 + R2) % R2;
      meas.push([m1, m2, unwrap(m1, m2, R1, R2, Rall)]);
    }
    meas.forEach(([m1, m2, mu]) => { KB.dot(ctx, v, w.p.d, m1, 2.5, c.line); KB.dot(ctx, v, w.p.d, m2, 2.5, c.acc); KB.dot(ctx, v, w.p.d, mu, 2.5, c.green); });
    KB.path(ctx, v, [[w.p.d, 0], [w.p.d, DMAX]], c.faint, 1, [3, 3]);
    const wrong = meas.filter((q) => Math.abs(q[2] - w.p.d) > 0.3).length;
    w.say(`<span style="color:${c.line}">━</span> f1 wraps every <b>${R1.toFixed(2)} m</b> · <span style="color:${c.acc}">- -</span> f2 every <b>${R2.toFixed(2)} m</b> · ` +
      `<span style="color:${c.green}">··</span> both together every <b>${Rall.toFixed(2)} m</b><br>` +
      `Depth noise from ${w.p.sp}° of phase noise: ${((C / (4 * Math.PI * f1)) * sp * 100).toFixed(1)} cm at f1. ` +
      `Unwrapping picked the wrong wrap in ${wrong} of 40 shots. Higher frequency = finer depth but shorter range before it wraps.`);
  }
});

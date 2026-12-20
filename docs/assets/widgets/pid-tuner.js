/* PID tuner: a mass with friction, pushed by a PID controller toward a set point.
 * Plant:  m x'' + c x' = u      Controller:  u = Kp e + Ki ∫e dt + Kd de/dt
 * Usage:  <div class="kb-widget" data-widget="pid-tuner" data-kp="8" data-ki="2" data-kd="3"></div>
 */
KB.register("pid-tuner", (el, opts) => {
  const p = {
    kp: +(opts.kp ?? 8), ki: +(opts.ki ?? 2), kd: +(opts.kd ?? 3),
    m: +(opts.m ?? 1), c: +(opts.c ?? 0.5), umax: +(opts.umax ?? 50),
  };
  const T = 10, dt = 0.002;
  el.innerHTML = `
    <canvas height="260"></canvas>
    <div class="kb-controls">
      ${slider("kp", "Kp (proportional)", 0, 40, 0.1)}
      ${slider("ki", "Ki (integral)", 0, 20, 0.1)}
      ${slider("kd", "Kd (derivative)", 0, 15, 0.1)}
      ${slider("m", "Mass m [kg]", 0.2, 5, 0.1)}
      ${slider("umax", "Actuator limit |u| [N]", 1, 50, 1)}
    </div>
    <div class="kb-readout"></div>`;
  function slider(k, label, min, max, step) {
    return `<label>${label}: <b data-v="${k}">${p[k]}</b>
      <input type="range" data-k="${k}" min="${min}" max="${max}" step="${step}" value="${p[k]}"></label>`;
  }
  const canvas = el.querySelector("canvas"), ctx = canvas.getContext("2d");
  const readout = el.querySelector(".kb-readout");
  el.querySelectorAll("input[type=range]").forEach((inp) =>
    inp.addEventListener("input", () => {
      p[inp.dataset.k] = +inp.value;
      el.querySelector(`[data-v="${inp.dataset.k}"]`).textContent = inp.value;
      draw();
    }));

  function simulate() {
    let x = 0, v = 0, integ = 0, prevE = 1;
    const ts = [], xs = [], us = [];
    for (let t = 0; t <= T; t += dt) {
      const e = 1 - x;
      integ += e * dt;
      const deriv = (e - prevE) / dt; prevE = e;
      let u = p.kp * e + p.ki * integ + p.kd * deriv;
      u = Math.max(-p.umax, Math.min(p.umax, u));
      const a = (u - p.c * v) / p.m;
      v += a * dt; x += v * dt;
      if (Math.round(t / dt) % 10 === 0) { ts.push(t); xs.push(x); us.push(u); }
    }
    return { ts, xs, us };
  }

  function metrics({ ts, xs }) {
    const peak = Math.max(...xs);
    const overshoot = Math.max(0, (peak - 1) * 100);
    let settle = null;
    for (let i = xs.length - 1; i >= 0; i--) if (Math.abs(xs[i] - 1) > 0.02) { settle = ts[i + 1] ?? null; break; }
    if (settle === null && Math.abs(xs[0] - 1) <= 0.02) settle = 0;
    const rise = ts[xs.findIndex((x) => x >= 0.9)];
    return { overshoot, settle, rise, sse: 1 - xs[xs.length - 1] };
  }

  function draw() {
    const dpr = window.devicePixelRatio || 1;
    const W = canvas.clientWidth, H = 260;
    canvas.width = W * dpr; canvas.height = H * dpr;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    const fg = KB.css("--md-default-fg-color") || "#333";
    const grid = KB.css("--md-default-fg-color--lightest") || "#ddd";
    const line = KB.css("--md-primary-fg-color") || "#673ab7";
    const acc = KB.css("--md-accent-fg-color") || "#ffc107";
    const L = 42, R = 10, Tp = 10, B = 28;
    const ymax = 1.8, ymin = -0.1;
    const X = (t) => L + (t / T) * (W - L - R);
    const Y = (y) => Tp + (1 - (y - ymin) / (ymax - ymin)) * (H - Tp - B);
    ctx.clearRect(0, 0, W, H);
    ctx.font = "11px sans-serif"; ctx.fillStyle = fg; ctx.strokeStyle = grid; ctx.lineWidth = 1;
    for (let y = 0; y <= 1.75; y += 0.25) {
      ctx.beginPath(); ctx.moveTo(L, Y(y)); ctx.lineTo(W - R, Y(y)); ctx.stroke();
      if (y % 0.5 === 0) ctx.fillText(y.toFixed(1), 8, Y(y) + 4);
    }
    for (let t = 0; t <= T; t += 2) ctx.fillText(t + " s", X(t) - 8, H - 8);
    ctx.fillStyle = grid; ctx.fillRect(L, Y(1.02), W - L - R, Y(0.98) - Y(1.02)); // ±2% band
    ctx.setLineDash([6, 4]); ctx.strokeStyle = acc; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.moveTo(X(0), Y(1)); ctx.lineTo(X(T), Y(1)); ctx.stroke(); ctx.setLineDash([]);
    const sim = simulate();
    ctx.strokeStyle = line; ctx.lineWidth = 2.2; ctx.beginPath();
    sim.ts.forEach((t, i) => { const y = Math.max(ymin, Math.min(ymax, sim.xs[i])); i ? ctx.lineTo(X(t), Y(y)) : ctx.moveTo(X(t), Y(y)); });
    ctx.stroke();
    const m = metrics(sim);
    const f = (v, u) => (v === undefined || v === null ? "never" : v.toFixed(2) + u);
    readout.textContent = `rise time ${f(m.rise, " s")} · overshoot ${m.overshoot.toFixed(1)} % · ` +
      `2% settling ${f(m.settle, " s")} · error at 10 s ${m.sse.toFixed(3)}`;
  }
  draw();
  new ResizeObserver(draw).observe(canvas);
});

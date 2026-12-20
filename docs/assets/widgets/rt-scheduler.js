/* Three periodic tasks on one CPU core, scheduled with fixed priorities.
 *   Rate-monotonic (RM): shorter period → higher priority, preemptive.
 *   Utilisation U = Σ Cᵢ/Tᵢ.  RM guarantees every deadline if U ≤ n(2^{1/n} − 1)  (0.780 for n = 3).
 *   "Non-preemptive FIFO" runs whatever was released first, to completion, like a simple main loop.
 */
KB.register("rt-scheduler", (el) => {
  const w = KB.ui(el, {
    height: 290,
    caption: "Each row is a task. Coloured blocks are when it runs on the CPU; ticks mark its releases (each is also the deadline of the previous job). Red marks are missed deadlines.",
    controls: [
      { k: "sched", label: "Scheduler", options: ["rate-monotonic (preemptive)", "non-preemptive FIFO"], value: "rate-monotonic (preemptive)" },
      { k: "c1", label: "control loop: compute C₁ [ms] every 5 ms", min: 0.5, max: 4, step: 0.1, value: 1.5 },
      { k: "c2", label: "state estimator: C₂ [ms] every 10 ms", min: 0.5, max: 8, step: 0.1, value: 3 },
      { k: "c3", label: "logging: C₃ [ms] every 25 ms", min: 0.5, max: 20, step: 0.5, value: 6 },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const tasks = [{ n: "control 200 Hz", T: 5, C: w.p.c1, col: c.line }, { n: "estimator 100 Hz", T: 10, C: w.p.c2, col: c.acc }, { n: "logging 40 Hz", T: 25, C: w.p.c3, col: c.amber }];
    const horizon = 50, dt = 0.05, steps = Math.round(horizon / dt);
    const jobs = []; tasks.forEach((t, i) => { for (let r = 0; r < horizon; r += t.T) jobs.push({ i, rel: r, dl: r + t.T, rem: t.C, done: null }); });
    const run = []; let cur = null; const misses = [];
    for (let s = 0; s < steps; s++) {
      const t = s * dt + 1e-9;
      const ready = jobs.filter((j) => j.rel <= t && j.rem > 1e-9);
      let pick = null;
      if (w.p.sched.startsWith("rate")) pick = ready.sort((a, b) => tasks[a.i].T - tasks[b.i].T || a.rel - b.rel)[0];
      else { if (cur && cur.rem > 1e-9) pick = cur; else pick = ready.sort((a, b) => a.rel - b.rel || a.i - b.i)[0]; }
      cur = pick || null;
      if (pick) { pick.rem -= dt; run.push([t, pick.i]); if (pick.rem <= 1e-9) pick.done = t + dt; }
    }
    jobs.forEach((j) => { if (j.dl <= horizon + 1e-9 && (j.done === null || j.done > j.dl + 1e-6)) misses.push(j); });
    const L = 110, R = 10, rowH = (H - 40) / 3, X = (t) => L + (t / horizon) * (W - L - R);
    tasks.forEach((tk, r) => {
      const y = 10 + r * rowH;
      ctx.fillStyle = c.fg; ctx.fillText(tk.n, 6, y + rowH / 2); ctx.fillStyle = c.muted; ctx.fillText(`C=${tk.C} ms, T=${tk.T} ms`, 6, y + rowH / 2 + 13);
      ctx.strokeStyle = c.grid; ctx.beginPath(); ctx.moveTo(L, y + rowH - 6); ctx.lineTo(W - R, y + rowH - 6); ctx.stroke();
      for (let rl = 0; rl <= horizon; rl += tk.T) { ctx.strokeStyle = c.muted; ctx.beginPath(); ctx.moveTo(X(rl), y + 4); ctx.lineTo(X(rl), y + rowH - 6); ctx.stroke(); }
    });
    run.forEach(([t, i]) => { const y = 10 + i * rowH; ctx.fillStyle = tasks[i].col; ctx.fillRect(X(t), y + 10, X(t + dt) - X(t) + 0.5, rowH - 20); });
    misses.forEach((j) => { const y = 10 + j.i * rowH; ctx.fillStyle = c.red; ctx.beginPath(); ctx.arc(X(j.dl), y + 8, 5, 0, 2 * Math.PI); ctx.fill(); });
    ctx.fillStyle = c.muted; for (let t = 0; t <= horizon; t += 10) ctx.fillText(t + " ms", X(t) - 8, H - 12);
    const U = tasks.reduce((s, t) => s + t.C / t.T, 0), bound = 3 * (Math.pow(2, 1 / 3) - 1);
    const byTask = tasks.map((_, i) => misses.filter((m) => m.i === i).length);
    w.say(`CPU utilisation U = ΣC/T = <b>${(U * 100).toFixed(0)}%</b> · rate-monotonic guarantee holds if U ≤ ${(bound * 100).toFixed(1)}%${U > 1 ? " · over 100%: no scheduler can make it" : ""} · ` +
      `missed deadlines in 50 ms: control ${byTask[0]}, estimator ${byTask[1]}, logging ${byTask[2]}` +
      (w.p.sched.startsWith("non") && byTask[0] ? ". The long logging job blocks the control loop: this is why time-critical work goes in a higher-priority task or interrupt, not in the main loop." : ""));
  }
});

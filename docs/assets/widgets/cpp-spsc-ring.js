/* Lock-free SPSC ring buffer: a producer and a consumer at different rates; watch head, tail, fill and drops.
 * Shown in slow motion: 1 second on screen = 20 ms of robot time.
 * Usage: <div class="kb-widget" data-widget="cpp-spsc-ring"></div>
 */
KB.register("cpp-spsc-ring", (el) => {
  const SLOW = 0.02;
  const w = KB.ui(el, {
    height: 280,
    controls: [
      { k: "prod", label: "Producer (IMU driver) [Hz]", min: 100, max: 2000, step: 50, value: 1000 },
      { k: "cons", label: "Consumer (control loop) [Hz]", min: 100, max: 2000, step: 50, value: 500 },
      { k: "N", label: "Ring size N", options: ["4", "8", "16", "32"], value: "8" },
      { k: "policy", label: "Consumer each cycle", options: ["drain everything waiting", "pop one sample"] },
      { k: "jitter", label: "Consumer stalls 3 ms now and then", check: true, value: false },
      { k: "reset", button: "Reset" },
    ],
    onChange: (k) => { if (k === "N") reset(); },
    onButton: () => reset(),
  }, draw);
  let s;
  function reset() {
    s = { t: 0, head: 0, tail: 0, nextP: 0, nextC: 0, pushed: 0, popped: 0, dropped: 0, buf: [], hist: [], stall: 0, maxLat: 0, rng: KB.rng(7) };
  }
  reset();
  KB.loop(w, (dt) => {
    const N = +w.p.N, simDt = dt * SLOW, end = s.t + simDt;
    while (true) {
      const tp = s.nextP, tc = s.nextC;
      if (Math.min(tp, tc) > end) break;
      if (tp <= tc) {
        s.t = tp; s.nextP += 1 / w.p.prod;
        if (s.head - s.tail === N) s.dropped++; else { s.buf[s.head % N] = s.t; s.head++; s.pushed++; }
      } else {
        s.t = tc;
        let period = 1 / w.p.cons;
        if (w.p.jitter && s.rng() < 0.03) period += 0.003;
        s.nextC += period;
        const n = w.p.policy.startsWith("drain") ? s.head - s.tail : Math.min(1, s.head - s.tail);
        for (let i = 0; i < n; i++) { s.maxLat = Math.max(s.maxLat, s.t - s.buf[s.tail % N]); s.tail++; s.popped++; }
      }
    }
    s.t = end;
    s.hist.push(s.head - s.tail); if (s.hist.length > 240) s.hist.shift();
    draw();
  });

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g, N = +w.p.N;
    const cx = 150, cy = 130, R = 88, r0 = 54;
    for (let i = 0; i < N; i++) {
      const a0 = (i / N) * 2 * Math.PI - Math.PI / 2, a1 = ((i + 1) / N) * 2 * Math.PI - Math.PI / 2;
      const filled = (i - s.tail % N + N) % N < s.head - s.tail;
      ctx.beginPath(); ctx.arc(cx, cy, R, a0 + 0.02, a1 - 0.02); ctx.arc(cx, cy, r0, a1 - 0.02, a0 + 0.02, true); ctx.closePath();
      ctx.fillStyle = filled ? c.line : c.card; ctx.fill(); ctx.strokeStyle = c.faint; ctx.lineWidth = 1; ctx.stroke();
    }
    const mark = (idx, col, label, rr, lr = R + 22) => {
      const a = ((idx % N) / N) * 2 * Math.PI - Math.PI / 2;
      ctx.strokeStyle = col; ctx.lineWidth = 2.5; ctx.beginPath(); ctx.moveTo(cx + rr * Math.cos(a), cy + rr * Math.sin(a)); ctx.lineTo(cx + (R + 14) * Math.cos(a), cy + (R + 14) * Math.sin(a)); ctx.stroke();
      ctx.fillStyle = col; ctx.fillText(label, cx + lr * Math.cos(a) - 12, cy + lr * Math.sin(a) + 4);
    };
    mark(s.tail, c.green, "tail", r0 - 8);
    mark(s.head, c.acc, "head", r0 - 16, R + 36);
    ctx.fillStyle = c.fg; ctx.font = "13px Inter, sans-serif"; ctx.textAlign = "center";
    ctx.fillText(`${s.head - s.tail}/${N}`, cx, cy + 5); ctx.textAlign = "left"; ctx.font = "11px Inter, sans-serif";
    // fill history
    const x0 = 300, x1 = W - 14, y0 = 40, y1 = 200;
    ctx.fillStyle = c.muted; ctx.fillText("samples waiting in the ring (last ~5 s on screen)", x0, y0 - 10);
    ctx.strokeStyle = c.grid; ctx.strokeRect(x0, y0, x1 - x0, y1 - y0);
    ctx.setLineDash([4, 4]); ctx.strokeStyle = c.red; ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y0); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = c.red; ctx.fillText("full: next push is dropped", x1 - 150, y0 + 12);
    ctx.strokeStyle = c.line; ctx.lineWidth = 1.8; ctx.beginPath();
    s.hist.forEach((v, i) => { const x = x0 + (i / 240) * (x1 - x0), y = y1 - (v / N) * (y1 - y0); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
    ctx.stroke();
    ctx.fillStyle = c.fg; ctx.font = "11px 'JetBrains Mono', monospace";
    ctx.fillText(`pushed ${s.pushed}   popped ${s.popped}   dropped ${s.dropped}`, x0, y1 + 24);
    ctx.fillText(`robot time ${(s.t * 1000).toFixed(0)} ms   worst sample age ${(s.maxLat * 1000).toFixed(1)} ms`, x0, y1 + 42);
    const rate = w.p.prod / w.p.cons;
    w.say(`${rate.toFixed(2)} samples arrive per control cycle. ` + (s.dropped ? `<b style="color:${c.red}">Dropping samples</b>: the producer lapped the consumer. Bigger N absorbs bursts, but only a faster (or draining) consumer fixes a steady overload.` : "No drops: the consumer keeps up. Neither thread ever waits on a lock."));
  }
});

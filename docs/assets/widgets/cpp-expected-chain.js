/* std::expected chain: a value flows through read -> and_then -> transform -> value_or; an error skips ahead.
 * Usage: <div class="kb-widget" data-widget="cpp-expected-chain"></div>
 */
KB.register("cpp-expected-chain", (el) => {
  const w = KB.ui(el, {
    height: 230,
    controls: [
      { k: "raw", label: "Raw IMU yaw rate [rad/s]", min: -50, max: 50, step: 0.5, value: 0.5 },
      { k: "timeout", label: "Sensor times out", check: true, value: false },
      { k: "nan", label: "Sensor returns NaN", check: true, value: false },
    ],
    onChange: () => restart(),
  }, draw);
  let t = 0, anim = null;
  function restart() { t = 0; if (anim) anim.stop(); anim = KB.loop(w, (dt) => { t += dt * 1.4; draw(); return t < 4.2; }); }

  function run() {
    const out = [];
    let val = null, err = null;
    if (w.p.timeout) err = "Timeout"; else if (w.p.nan) err = "NotANumber"; else val = w.p.raw;
    out.push(err ? { err } : { val: `Reading{${val}}` });
    if (!err && Math.abs(val) > 35) err = "OutOfRange";
    out.push(err ? { err, skipped: out[0].err !== undefined } : { val: `Reading{${val}}` });
    const deg = err ? null : val * 57.2958;
    out.push(err ? { err, skipped: true } : { val: `${deg.toFixed(2)} deg/s` });
    out.push(err ? { val: "0.0 (fallback)", fallback: true } : { val: `${deg.toFixed(2)}` });
    return { out, err };
  }

  function draw() {
    const g = w.frame(), { ctx, W, c } = g, { out, err } = run();
    const names = ["read_imu(...)", ".and_then(check_range)", ".transform(to_deg)", ".value_or(0.0)"];
    const bw = (W - 40) / 4 - 14, y = 50, bh = 70;
    names.forEach((n, i) => {
      const x = 20 + i * (bw + 18), o = out[i], reached = t > i;
      const isErrHere = o.err && !o.skipped, col = !reached ? c.faint : o.fallback ? c.amber : o.skipped ? c.faint : isErrHere ? c.red : c.line;
      ctx.globalAlpha = reached ? 1 : 0.5;
      ctx.strokeStyle = col; ctx.lineWidth = isErrHere ? 2.4 : 1.5; ctx.setLineDash(o.skipped ? [5, 4] : []);
      ctx.beginPath(); ctx.roundRect(x, y, bw, bh, 8); ctx.stroke(); ctx.setLineDash([]);
      ctx.font = "11px 'JetBrains Mono', monospace"; ctx.fillStyle = c.fg; ctx.fillText(n.length * 6.6 > bw - 8 ? n.slice(0, Math.floor((bw - 8) / 6.6)) : n, x + 6, y + 18);
      ctx.font = "11px Inter, sans-serif";
      if (reached) {
        ctx.fillStyle = o.skipped ? c.faint : o.err ? c.red : o.fallback ? c.amber : c.green;
        ctx.fillText(o.skipped ? "skipped" : o.err ? `unexpected(${o.err})` : o.val, x + 6, y + 42);
        if (o.skipped) { ctx.fillStyle = c.faint; ctx.fillText(`passes ${o.err} on`, x + 6, y + 58); }
      }
      ctx.globalAlpha = 1;
      if (i < 3) { ctx.strokeStyle = c.faint; ctx.beginPath(); ctx.moveTo(x + bw + 2, y + bh / 2); ctx.lineTo(x + bw + 16, y + bh / 2); ctx.stroke(); }
    });
    // token
    const k = Math.min(3, Math.floor(t)), f = Math.min(1, t - k), x0 = 20 + k * (bw + 18) + bw / 2;
    const tokX = t >= 3.99 ? 20 + 3 * (bw + 18) + bw / 2 : x0 + f * (bw + 18) * (k < 3 ? 1 : 0);
    const tokErr = err && (out.findIndex((o) => o.err) <= k) && t < 3.99;
    ctx.fillStyle = tokErr ? c.red : (t >= 3.99 && err ? c.amber : c.green);
    ctx.beginPath(); ctx.arc(tokX, y + bh + 26, 8, 0, 7); ctx.fill();
    ctx.fillStyle = c.muted; ctx.fillText(tokErr ? "error travelling" : "value travelling", Math.min(tokX + 12, W - 110), y + bh + 30);
    ctx.font = "12px 'JetBrains Mono', monospace"; ctx.fillStyle = c.fg;
    ctx.fillText(`yaw_rate_deg(${w.p.timeout}, ${w.p.nan ? "NaN" : w.p.raw}) == ${out[3].val.replace(" (fallback)", "")}`, 20, 26);
    w.say(err ? `The first failing step decided the error (<b>${err}</b>); every later step was skipped automatically and value_or supplied the fallback.`
      : "No error: each step received the previous value and transformed it.");
  }
  restart();
});

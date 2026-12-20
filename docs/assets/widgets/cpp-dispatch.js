/* Virtual vs template dispatch: follow a call through object -> vptr -> vtable -> function, or straight to a stamped-out copy.
 * Usage: <div class="kb-widget" data-widget="cpp-dispatch"></div>
 */
KB.register("cpp-dispatch", (el) => {
  const objs = ["Sonar", "Lidar", "Sonar"], val = { Sonar: 1.2, Lidar: 4.7 };
  const w = KB.ui(el, {
    height: 270,
    controls: [
      { k: "mode", label: "Dispatch", options: ["virtual (decided at run time)", "template (decided at compile time)"] },
      { k: "call", button: "Call read() on next sensor" },
    ],
    onChange: () => { cur = -1; hop = 0; draw(); },
    onButton: () => { cur = (cur + 1) % 3; hop = 0; if (anim) anim.stop(); anim = KB.loop(w, (dt) => { hop += dt * 2.2; draw(); return hop < 4; }); },
  }, draw);
  let cur = -1, hop = 0, anim = null;

  function box(ctx, x, y, bw, bh, col, lit, lines, c) {
    ctx.strokeStyle = col; ctx.lineWidth = lit ? 2.6 : 1.2; ctx.globalAlpha = lit ? 1 : 0.8;
    ctx.beginPath(); ctx.roundRect(x, y, bw, bh, 6); ctx.stroke();
    if (lit) { ctx.fillStyle = col; ctx.globalAlpha = 0.12; ctx.fill(); }
    ctx.globalAlpha = 1; ctx.fillStyle = c.fg; ctx.font = "11px 'JetBrains Mono', monospace";
    lines.forEach((s, i) => ctx.fillText(s, x + 8, y + 16 + i * 15));
  }
  function arrow(ctx, x0, y0, x1, y1, col, lit) {
    ctx.strokeStyle = col; ctx.lineWidth = lit ? 2.4 : 1; ctx.globalAlpha = lit ? 1 : 0.35;
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
    const a = Math.atan2(y1 - y0, x1 - x0); ctx.fillStyle = col;
    ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x1 - 7 * Math.cos(a - 0.4), y1 - 7 * Math.sin(a - 0.4)); ctx.lineTo(x1 - 7 * Math.cos(a + 0.4), y1 - 7 * Math.sin(a + 0.4)); ctx.fill();
    ctx.globalAlpha = 1;
  }

  function draw() {
    const g = w.frame(), { ctx, W, c } = g, virt = w.p.mode.startsWith("virtual");
    const cw = (W - 40) / 3, colX = [14, 14 + cw + 6, 14 + 2 * (cw + 6)], bw = cw - 14;
    ctx.font = "11px Inter, sans-serif"; ctx.fillStyle = c.muted;
    const head = virt ? ["objects in vector<unique_ptr<Sensor>>", "vtables (one per class)", "function bodies"] : ["call sites (types known)", "", "copies the compiler stamped out"];
    head.forEach((h, i) => ctx.fillText(h, colX[i], 14));
    const T = objs[cur] || null;
    if (virt) {
      objs.forEach((o, i) => box(ctx, colX[0], 26 + i * 76, bw, 58, c.line, i === cur && hop > 0, [`${o}`, "  vptr ─────►", "  ...data"], c));
      const vt = { Sonar: 40, Lidar: 140 };
      Object.entries(vt).forEach(([n, y]) => box(ctx, colX[1], y, bw, 62, c.acc, T === n && hop > 1, [`vtable for ${n}`, " [0] ~" + n + "()", " [1] read() ──►"], c));
      const fy = { Sonar: 40, Lidar: 140 };
      Object.entries(fy).forEach(([n, y]) => box(ctx, colX[2], y, bw, 62, c.green, T === n && hop > 2, [`${n}::read()`, `  return ${val[n]};`], c));
      objs.forEach((o, i) => arrow(ctx, colX[0] + bw, 26 + i * 76 + 26, colX[1], vt[o] + 14, c.line, i === cur && hop > 1));
      Object.keys(vt).forEach((n) => arrow(ctx, colX[1] + bw, vt[n] + 43, colX[2], fy[n] + 20, c.acc, T === n && hop > 2));
    } else {
      const sites = [["twice(sonar)", "Sonar"], ["twice(lidar)", "Lidar"], ["twice(sonar2)", "Sonar"]];
      sites.forEach(([s, n], i) => box(ctx, colX[0], 26 + i * 76, bw, 40, c.line, i === cur && hop > 0, [s, `  S = ${n}`], c));
      const fy = { Sonar: 40, Lidar: 150 };
      Object.entries(fy).forEach(([n, y]) => box(ctx, colX[2] - cw * 0.5, y, bw + cw * 0.5, 62, c.green, T === n && hop > 1, [`twice<${n}>(${n}& s)`, `  // inlined: s.read() is ${val[n]}`, `  return ${(2 * val[n]).toFixed(1)};`], c));
      sites.forEach(([, n], i) => arrow(ctx, colX[0] + bw, 26 + i * 76 + 20, colX[2] - cw * 0.5, fy[n] + 24, c.line, i === cur && hop > 1));
    }
    if (cur < 0) w.say("Press the button to make a call.");
    else w.say(virt
      ? `Call ${cur + 1}: load the object's vptr, load the read() slot from its vtable, jump. <b>2 memory loads + an indirect jump</b>, chosen at run time, so the compiler cannot inline it.`
      : `Call ${cur + 1}: the compiler already knew the type was ${T}, generated twice&lt;${T}&gt; and inlined read(). <b>No lookup at all</b>, but every type must be known while compiling.`);
  }
});

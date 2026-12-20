/* Global vs rolling shutter, with motion blur, on a spinning propeller and a moving pole.
 *   global:  every row is exposed over [t0, t0 + T_exp]
 *   rolling: row r is exposed over [t0 + (r/rows) T_read, ... + T_exp]
 * Usage: <div class="kb-widget" data-widget="shutter-sim"></div>
 */
KB.register("shutter-sim", (el) => {
  const w = KB.ui(el, {
    height: 280,
    controls: [
      { k: "rpm", label: "Propeller speed [rpm]", min: 0, max: 6000, step: 50, value: 1500 },
      { k: "tr", label: "Rolling readout time [ms]", min: 1, max: 40, step: 1, value: 20 },
      { k: "te", label: "Exposure time [ms]", min: 0.05, max: 10, step: 0.05, value: 0.2 },
      { k: "pole", label: "Pole speed [m/s at 2 m, f = 600 px]", min: 0, max: 20, step: 0.5, value: 5 },
    ],
  }, draw);
  const COLS = 120, ROWS = 90;

  function scene(x, y, t) {
    // propeller centred at (0.35, 0.5), two blades
    const dx = x - 0.35, dy = y - 0.5, r = Math.hypot(dx, dy);
    const ang = (w.p.rpm / 60) * 2 * Math.PI * t;
    if (r < 0.03) return 1;
    if (r < 0.3) {
      let a = Math.atan2(dy, dx) - ang;
      a = ((a % Math.PI) + Math.PI) % Math.PI;                    // two blades, 180° apart
      if (a < 0.16 || a > Math.PI - 0.16) return 1;
    }
    // vertical pole moving right: pixels/s = f v / Z, image width 1 = 640 px
    const px = 0.72 + ((600 * w.p.pole) / 2 / 640) * t;
    if (Math.abs(x - px) < 0.025) return 0.7;
    return 0;
  }

  function render(ctx, ox, oy, cw, ch, rolling, c) {
    const S = Math.max(1, Math.min(8, Math.ceil(w.p.te / 0.25)));
    const cellW = cw / COLS, cellH = ch / ROWS;
    ctx.fillStyle = c.card; ctx.fillRect(ox, oy, cw, ch);
    ctx.fillStyle = c.fg;
    for (let r = 0; r < ROWS; r++) {
      const t0 = rolling ? (r / ROWS) * (w.p.tr / 1000) : 0;
      for (let k = 0; k < COLS; k++) {
        let s = 0;
        for (let j = 0; j < S; j++) s += scene((k + 0.5) / COLS, (r + 0.5) / ROWS, t0 + ((j + 0.5) / S) * (w.p.te / 1000));
        s /= S;
        if (s > 0.02) { ctx.globalAlpha = s; ctx.fillRect(ox + k * cellW, oy + r * cellH, cellW + 0.5, cellH + 0.5); }
      }
    }
    ctx.globalAlpha = 1; ctx.strokeStyle = c.faint; ctx.strokeRect(ox, oy, cw, ch);
  }

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const gap = 16, cw = Math.min((W - gap) / 2, ((H - 24) * 4) / 3), ch = (cw * 3) / 4;
    const x0 = (W - 2 * cw - gap) / 2;
    render(ctx, x0, 18, cw, ch, false, c);
    render(ctx, x0 + cw + gap, 18, cw, ch, true, c);
    ctx.fillStyle = c.muted;
    ctx.fillText("Global shutter", x0, 12); ctx.fillText("Rolling shutter (rows read top to bottom)", x0 + cw + gap, 12);
    const tipBlur = (w.p.rpm / 60) * 2 * Math.PI * 0.3 * 640 * (w.p.te / 1000);
    const poleShift = ((600 * w.p.pole) / 2) * (w.p.tr / 1000);
    w.say(`Blade tip moves <b>${tipBlur.toFixed(1)} px</b> during one exposure (blur). ` +
      `In the rolling-shutter image the pole moves <b>${poleShift.toFixed(0)} px</b> between the top and bottom rows, so it leans.<br>` +
      `Rolling shutter bends straight lines and spinning blades; global shutter freezes the whole frame at one instant.`);
  }
});

/* Frame camera vs event camera watching a bright bar swing across a row of pixels.
 * Each event pixel fires when its log brightness has changed by the contrast threshold C:
 *   |log I(x, t) - log I_ref(x)| >= C   ->  event (x, t, polarity), then I_ref updates
 * Usage: <div class="kb-widget" data-widget="event-camera"></div>
 */
KB.register("event-camera", (el) => {
  const w = KB.ui(el, {
    height: 340,
    controls: [
      { k: "C", label: "Contrast threshold C", min: 0.05, max: 0.8, step: 0.01, value: 0.2 },
      { k: "hz", label: "Bar swings per second", min: 0.5, max: 10, step: 0.5, value: 3 },
      { k: "fps", label: "Frame camera rate [fps]", min: 5, max: 120, step: 5, value: 30 },
    ],
  }, draw);
  const NX = 64, T = 1, DT = 0.0002;

  const bright = (x, t) => {
    const centre = 0.5 + 0.35 * Math.sin(2 * Math.PI * w.p.hz * t);
    const d = (x / NX - centre) / 0.06;
    return 0.1 + 0.9 * Math.exp(-d * d * d * d);                 // flat-topped bright bar on a dim background
  };

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const half = (H - 30) / 2;
    const vF = KB.view({ x: 44, y: 14, w: W - 56, h: half - 14 }, [0, T], [0, NX]);
    const vE = KB.view({ x: 44, y: half + 30, w: W - 56, h: half - 14 }, [0, T], [0, NX]);
    // frames: each frame is a column of grey cells, blurred over a full frame period
    const fp = 1 / w.p.fps;
    for (let t = 0; t < T; t += fp) {
      for (let x = 0; x < NX; x++) {
        let s = 0; for (let j = 0; j < 4; j++) s += bright(x + 0.5, t + (j / 4) * fp); s /= 4;
        ctx.fillStyle = c.fg; ctx.globalAlpha = s * 0.9;
        ctx.fillRect(vF.X(t), vF.Y(x + 1), Math.max(1, vF.X(t + fp) - vF.X(t) - 1), vF.Y(x) - vF.Y(x + 1) + 0.5);
      }
    }
    ctx.globalAlpha = 1;
    // events
    let nOn = 0, nOff = 0;
    for (let x = 0; x < NX; x++) {
      let ref = Math.log(bright(x + 0.5, 0));
      for (let t = DT; t < T; t += DT) {
        const L = Math.log(bright(x + 0.5, t));
        while (L - ref >= w.p.C) { ref += w.p.C; nOn++; ctx.fillStyle = c.green; ctx.fillRect(vE.X(t) - 1, vE.Y(x + 0.5) - 1, 2, 2); }
        while (ref - L >= w.p.C) { ref -= w.p.C; nOff++; ctx.fillStyle = c.red; ctx.fillRect(vE.X(t) - 1, vE.Y(x + 0.5) - 1, 2, 2); }
      }
    }
    ctx.fillStyle = c.muted;
    ctx.fillText(`Frame camera, ${w.p.fps} fps (pixel row ↑, time →)`, 46, 10);
    ctx.fillText("Event camera: green = brighter, red = darker", 46, half + 26);
    ctx.fillText("time [s] →", W - 70, H - 4);
    const frameBytes = NX * w.p.fps, evBytes = (nOn + nOff) * 8;
    w.say(`${nOn + nOff} events in 1 s (${nOn} on, ${nOff} off) vs ${Math.round(w.p.fps)} frames. ` +
      `Frames arrive every ${(1000 / w.p.fps).toFixed(0)} ms and smear fast motion; events arrive within microseconds of the change, and only where something changed.<br>` +
      `Data for this one row: ${frameBytes} B/s of frames vs about ${evBytes} B/s of events (8 B each). Event data grows with motion: a busy scene can outrun frames, a still one produces nothing.`);
  }
});

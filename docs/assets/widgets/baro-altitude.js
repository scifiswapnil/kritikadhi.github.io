/* Barometric altitude, its slow weather drift, and a complementary filter with the accelerometer.
 *   h_baro = 44330 [1 - (p / p0)^(1/5.255)]       (near sea level, about 8.3 m per hPa)
 *   filter: v̂ += (a_z - b̂) dt + k1 (h_baro - ĥ) dt,   ĥ += v̂ dt + k2 (h_baro - ĥ) dt,   k2 = 2/τ, k1 = 1/τ²
 * Usage: <div class="kb-widget" data-widget="baro-altitude"></div>
 */
KB.register("baro-altitude", (el) => {
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "noise", label: "Barometer noise σ [m]", min: 0, max: 2, step: 0.05, value: 0.4 },
      { k: "drift", label: "Weather pressure change [hPa/h]", min: -4, max: 4, step: 0.1, value: 2 },
      { k: "tau", label: "Filter time constant τ [s]", min: 0.2, max: 20, step: 0.1, value: 3 },
      { k: "bias", label: "Accelerometer bias [m/s²]", min: -0.3, max: 0.3, step: 0.01, value: 0.05 },
      { k: "seed", button: "New noise" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 2;
  const P0 = 1013.25;
  const hOf = (p, p0) => 44330 * (1 - Math.pow(p / p0, 1 / 5.255));
  const pOf = (h) => P0 * Math.pow(1 - h / 44330, 5.255);

  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const r = KB.rng(seed), T = 600, dt = 0.1;
    // a drone climbs to 10 m, hovers, hops to 25 m, comes back down
    const hTrue = (t) => t < 30 ? 0 : t < 60 ? 10 * (1 - Math.cos((Math.PI * (t - 30)) / 30)) / 2 : t < 300 ? 10 + 15 * Math.max(0, Math.min(1, (t - 200) / 20)) - 15 * Math.max(0, Math.min(1, (t - 260) / 20)) : t < 330 ? 10 * (1 + Math.cos((Math.PI * (t - 300)) / 30)) / 2 : 0;
    const truth = [], baro = [], fused = [], dead = [];
    let hh = 0, vh = 0, hd = 0, vd = 0, hp = 0, vp = 0;
    let errF = 0, errB = 0, n = 0;
    for (let k = 0; k <= T / dt; k++) {
      const t = k * dt, h = hTrue(t);
      const a = (hTrue(t + dt) - 2 * h + hTrue(Math.max(0, t - dt))) / (dt * dt);
      const pNow = pOf(h) + (w.p.drift * t) / 3600;                 // the air pressure itself changes with the weather
      const hb = hOf(pNow, P0) + w.p.noise * r.normal();            // the drone still assumes the take-off p0
      const az = a + w.p.bias + 0.05 * r.normal();
      const k2 = 2 / w.p.tau, k1 = 1 / (w.p.tau * w.p.tau), e = hb - hh;
      vh += (az + k1 * e) * dt; hh += (vh + k2 * e) * dt;
      vd += az * dt; hd += vd * dt;                                 // accelerometer alone
      if (k % 5 === 0) { truth.push([t, h]); baro.push([t, hb]); fused.push([t, hh]); dead.push([t, hd]); }
      errF += (hh - h) ** 2; errB += (hb - h) ** 2; n++;
    }
    const v = KB.axes(g, [0, T], [-6, 32], { xlabel: "time [s]", ylabel: "altitude [m]", xstep: 100 });
    ctx.save(); ctx.beginPath(); ctx.rect(v.box.x, v.box.y, v.box.w, v.box.h); ctx.clip();
    baro.forEach(([t, hb], i) => { if (i % 2 === 0) KB.dot(ctx, v, t, hb, 1.3, c.faint); });
    KB.path(ctx, v, dead, c.amber, 1.4, [5, 3]);
    KB.path(ctx, v, truth, c.fg, 1.6, [5, 4]);
    KB.path(ctx, v, fused, c.line, 2.2);
    ctx.restore();
    const driftM = Math.abs(hOf(pOf(0) + (w.p.drift * T) / 3600, P0));
    w.say(`<span style="color:${c.faint}">●</span> barometer &nbsp; <span style="color:${c.amber}">- -</span> accelerometer integrated twice &nbsp; <b>- -</b> truth &nbsp; <span style="color:${c.line}">━</span> fused<br>` +
      `RMS error: barometer ${Math.sqrt(errB / n).toFixed(2)} m, fused ${Math.sqrt(errF / n).toFixed(2)} m. ` +
      `A ${w.p.drift} hPa/h weather change alone shifts the barometer by ${driftM.toFixed(1)} m in 10 minutes. ` +
      `Small τ trusts the barometer (noisy), large τ trusts the accelerometer (drifts with its bias).`);
  }
});

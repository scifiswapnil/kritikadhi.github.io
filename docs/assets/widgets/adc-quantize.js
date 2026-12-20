/* From a sensor voltage to a number: a voltage divider / bridge output, an ADC with N bits and reference V_ref.
 *   code = round(V_in / V_ref · (2^N − 1)),   LSB = V_ref / 2^N,   quantisation noise σ = LSB / √12
 * Shown on a slow sensor signal (for example a strain-gauge bridge after an amplifier).
 */
KB.register("adc-quantize", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "Grey: the true analogue voltage. Steps: what the ADC reports. Bottom strip: the error between them.",
    controls: [
      { k: "bits", label: "ADC resolution [bits]", min: 2, max: 16, step: 1, value: 6 },
      { k: "vref", label: "reference V_ref [V]", min: 1, max: 5, step: 0.1, value: 3.3 },
      { k: "gain", label: "amplifier gain", min: 1, max: 200, step: 1, value: 100 },
      { k: "noise", label: "analogue noise [mV rms]", min: 0, max: 20, step: 0.5, value: 0 },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, c, H } = g;
    const { bits, vref, gain, noise } = w.p, levels = 2 ** bits, lsb = vref / levels;
    // sensor: bridge output of a few mV around a 1.65 V bias, amplified
    const sens = (t) => 0.012 * Math.sin(2 * Math.PI * 0.6 * t) + 0.006 * Math.sin(2 * Math.PI * 1.7 * t + 1);
    const top = { ...g, H: H * 0.72 };
    const v = KB.axes(top, [0, 2], [0, Math.max(3.5, vref * 1.05)], { xlabel: "t [s]", ylabel: "V at ADC pin", bottom: 22 });
    const r = KB.rng(3), raw = [], q = [], err = []; let clip = false;
    for (let i = 0; i <= 400; i++) {
      const t = i / 200, vin = 1.65 + gain * sens(t) + (noise / 1000) * r.normal();
      let code = Math.round((vin / vref) * (levels - 1)); if (code < 0 || code > levels - 1) clip = true; code = Math.max(0, Math.min(levels - 1, code));
      const vq = (code / (levels - 1)) * vref; raw.push([t, vin]); q.push([t, vq]); err.push([t, vq - vin]);
    }
    KB.path(ctx, v, [[0, vref], [2, vref]], c.red, 1, [4, 4]); ctx.fillStyle = c.red; ctx.fillText("V_ref", v.X(1.9), v.Y(vref) - 4);
    KB.path(ctx, v, raw, c.faint, 3);
    ctx.strokeStyle = c.acc; ctx.lineWidth = 1.8; ctx.beginPath();
    q.forEach((p, i) => { if (!i) ctx.moveTo(v.X(p[0]), v.Y(p[1])); else { ctx.lineTo(v.X(p[0]), v.Y(q[i - 1][1])); ctx.lineTo(v.X(p[0]), v.Y(p[1])); } }); ctx.stroke();
    ctx.save(); ctx.translate(0, H * 0.72);
    const emax = Math.max(lsb, ...err.map((e) => Math.abs(e[1]))) * 1.2;
    const v2 = KB.axes({ ...g, H: H * 0.28 }, [0, 2], [-emax, emax], { nolabels: true, top: 4, bottom: 8 });
    KB.path(ctx, v2, err, c.amber, 1.2); ctx.fillStyle = c.muted; ctx.fillText("error", 6, 14);
    ctx.restore();
    const strainRes = lsb / gain * 1e6;
    w.say(`${levels} levels · 1 LSB = <b>${(lsb * 1000).toFixed(2)} mV</b> at the pin = ${strainRes.toFixed(1)} µV at the sensor · quantisation noise ≈ LSB/√12 = ${(lsb / Math.sqrt(12) * 1000).toFixed(2)} mV rms` +
      (clip ? ` · <b>clipping</b>: the amplified signal leaves 0…V_ref, so lower the gain` : "") +
      ` · ideal SNR for a full-scale sine ≈ 6.02·N + 1.76 = ${(6.02 * bits + 1.76).toFixed(0)} dB`);
  }
});

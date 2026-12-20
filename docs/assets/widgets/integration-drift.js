/* Integrating a noisy, biased signal: what happens to an IMU on a table.
 *   true acceleration 0;  measured a_m = b + n,  n ~ N(0, σ²)
 *   v_k = v_{k-1} + a_m Δt,   p_k = p_{k-1} + v_k Δt
 * Bias grows velocity like t and position like t²; white noise grows them like √t and t^1.5.
 */
KB.register("integration-drift", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "An accelerometer lying still for 60 s. The truth is zero everywhere. Five runs with different noise.",
    controls: [
      { k: "bias", label: "Bias b [m/s²]", min: 0, max: 0.05, step: 0.001, value: 0.01 },
      { k: "sig", label: "Noise σ per sample [m/s²]", min: 0, max: 0.2, step: 0.005, value: 0.05 },
      { k: "show", label: "Show", options: ["position (∫∫)", "velocity (∫)", "measurement"], value: "position (∫∫)" },
      { k: "seed", button: "New noise" },
    ],
    onButton() { seed++; draw(); },
  }, draw);
  let seed = 3;
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const dt = 0.01, N = 6000, runs = 5, cols = [c.line, c.acc, c.green, c.amber, c.pink];
    const sets = [];
    for (let r = 0; r < runs; r++) {
      const rnd = KB.rng(seed * 101 + r * 7 + 1); let v = 0, p = 0; const pts = [];
      for (let k = 0; k <= N; k++) {
        const a = w.p.bias + w.p.sig * rnd.normal(); v += a * dt; p += v * dt;
        if (k % 20 === 0) pts.push([k * dt, w.p.show.startsWith("pos") ? p : w.p.show.startsWith("vel") ? v : a]);
      }
      sets.push(pts);
    }
    const all = sets.flat().map((q) => q[1]); let hi = Math.max(0.01, ...all.map(Math.abs));
    const v = KB.axes(g, [0, 60], [-hi * 1.1, hi * 1.1], { xlabel: "t [s]", ylabel: w.p.show.split(" ")[0] });
    sets.forEach((s, i) => KB.path(ctx, v, s, cols[i], 1.5));
    // bias-only curve
    const bias = []; for (let t = 0; t <= 60; t += 0.5) bias.push([t, w.p.show.startsWith("pos") ? 0.5 * w.p.bias * t * t : w.p.show.startsWith("vel") ? w.p.bias * t : w.p.bias]);
    KB.path(ctx, v, bias, c.red, 2, [6, 4]);
    const T = 60, b = w.p.bias, s = w.p.sig * Math.sqrt(dt);
    w.say(`After 60 s, bias alone gives <b>${(0.5 * b * T * T).toFixed(2)} m</b> of position error (red dashed, grows as t²) and ${(b * T).toFixed(2)} m/s of velocity error (grows as t). ` +
      `White noise alone gives about ${(s * Math.sqrt(T)).toFixed(3)} m/s velocity spread (√t) and ${(s * Math.pow(T, 1.5) / Math.sqrt(3)).toFixed(2)} m position spread (t^1.5).`);
  }
});

/* Odometry drift. A differential-drive robot drives three laps of a rounded square. Its wheel encoders
 * are integrated with the robot's *believed* wheel radii and wheelbase:
 *   Δs = (ΔsR + ΔsL)/2,  Δθ = (ΔsR − ΔsL)/B,  x += Δs cos(θ + Δθ/2),  y += Δs sin(θ + Δθ/2),  θ += Δθ
 * Small calibration errors give systematic drift (the path bends the same way every lap); slip and
 * quantisation give random drift that grows with distance. Visual odometry mode chains noisy relative poses.
 */
KB.register("odometry-drift", (el) => {
  const w = KB.ui(el, {
    height: 420,
    controls: [
      { k: "src", label: "Odometry source", options: ["Wheel encoders", "Visual odometry"], value: "Wheel encoders" },
      { k: "eR", label: "Right wheel radius error [%]", min: -2, max: 2, step: 0.1, value: 0.5 },
      { k: "eB", label: "Wheelbase error [%]", min: -5, max: 5, step: 0.1, value: 1.5 },
      { k: "slip", label: "Random error (slip / VO noise)", min: 0, max: 3, step: 0.1, value: 1 },
      { k: "seed", button: "New noise" },
    ],
    onButton: () => { seed++; draw(); },
  }, draw);
  let seed = 1;
  const B = 0.4, dt = 0.05;

  function simulate() {
    const r = KB.rng(seed), wheel = w.p.src === "Wheel encoders";
    const kR = 1 + w.p.eR / 100, kB = 1 + w.p.eB / 100, sl = w.p.slip;
    // Command profile: straight 3 m, 90° turn of radius 0.5 m, four times per lap, three laps.
    const segs = [];
    for (let lap = 0; lap < 3; lap++) for (let s = 0; s < 4; s++) { segs.push([0.5, 0, 6]); segs.push([0.5, 1, Math.PI / 2]); }
    let T = [0, 0, 0], E = [0, 0, 0], dist = 0;
    const truth = [T.slice()], est = [E.slice()], err = [[0, 0]];
    segs.forEach(([v, om0, dur]) => {
      const n = Math.round(dur / dt), om = om0 * dur / (n * dt); // exact 90° turns despite rounding
      for (let k = 0; k < n; k++) {
        const dsR = (v + om * B / 2) * dt, dsL = (v - om * B / 2) * dt;
        // truth
        const ds = (dsR + dsL) / 2, dth = (dsR - dsL) / B;
        T = [T[0] + ds * Math.cos(T[2] + dth / 2), T[1] + ds * Math.sin(T[2] + dth / 2), T[2] + dth];
        dist += ds;
        let eds, edth;
        if (wheel) {
          // what the encoders report, interpreted with the believed geometry
          const mR = dsR * kR + sl * 0.002 * Math.sqrt(Math.abs(dsR)) * r.normal(), mL = dsL + sl * 0.002 * Math.sqrt(Math.abs(dsL)) * r.normal();
          eds = (mR + mL) / 2; edth = (mR - mL) / (B * kB);
        } else {
          eds = ds * (1 + sl * 0.01 * r.normal()); edth = dth + sl * 0.002 * r.normal();
        }
        E = [E[0] + eds * Math.cos(E[2] + edth / 2), E[1] + eds * Math.sin(E[2] + edth / 2), E[2] + edth];
        if (k % 4 === 0) { truth.push(T.slice()); est.push(E.slice()); err.push([dist, Math.hypot(E[0] - T[0], E[1] - T[1])]); }
      }
    });
    return { truth, est, err, dist };
  }

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const S = simulate();
    const all = S.truth.concat(S.est);
    const xr = [Math.min(...all.map((p) => p[0])) - 0.5, Math.max(...all.map((p) => p[0])) + 0.5];
    const yr = [Math.min(...all.map((p) => p[1])) - 0.5, Math.max(...all.map((p) => p[1])) + 0.5];
    const narrow = W < 560, topH = narrow ? 250 : H;
    const v = KB.axes({ ctx, W, H: topH, c }, xr, yr, { equal: true, width: narrow ? W : W * 0.56, xlabel: "x [m]", ylabel: "y [m]" });
    KB.path(ctx, v, S.truth, c.fg, 1.5, [5, 4]);
    KB.path(ctx, v, S.est, c.line, 2);
    const e = S.est[S.est.length - 1]; KB.pose(ctx, v, e[0], e[1], e[2], c.line, 10);
    KB.pose(ctx, v, 0, 0, 0, c.fg, 10);
    // Error vs distance
    const ox = narrow ? 0 : W * 0.58, oy = narrow ? topH : 0, ph = narrow ? H - topH : H;
    const maxE = Math.max(0.2, ...S.err.map((q) => q[1]));
    ctx.save(); ctx.translate(ox, oy);
    const v2 = KB.axes({ ctx, W: W - ox, H: ph, c }, [0, S.dist], [0, maxE * 1.1], { xlabel: "distance driven [m]", ylabel: "position error [m]" });
    KB.path(ctx, v2, S.err, c.red, 2);
    ctx.restore();
    const fin = S.err[S.err.length - 1][1];
    w.say(`<b>- -</b> true path (3 laps) &nbsp;<span style="color:${c.line}">━</span> odometry estimate &nbsp;<span style="color:${c.red}">━</span> error growth<br>` +
      `Drove ${S.dist.toFixed(1)} m · final error <b>${fin.toFixed(2)} m</b> (${(100 * fin / S.dist).toFixed(1)} % of distance) · heading error ${(Math.abs(KB.wrap(e[2] - S.truth[S.truth.length - 1][2])) * 180 / Math.PI).toFixed(1)}°`);
  }
});

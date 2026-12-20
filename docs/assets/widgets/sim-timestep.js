/* Inside a physics engine: a ball dropped onto a stiff floor, with a penalty contact force.
 *   m ẍ = −m g + F_contact,   F_contact = k·p − c·ẋ  when penetration p = −x > 0
 * Integrated with explicit Euler or semi-implicit Euler at step Δt. Stiff contacts need small steps:
 * the contact "spring" has frequency ω = √(k/m), and explicit methods need Δt well below 1/ω.
 */
KB.register("sim-timestep", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "Height of a 1 kg ball dropped from 1 m (top) and its total energy (bottom). The floor is a stiff spring-damper, as in many physics engines.",
    controls: [
      { k: "dt", label: "physics step Δt [ms]", min: 0.1, max: 20, step: 0.1, value: 2 },
      { k: "k", label: "contact stiffness k [N/m]", min: 1000, max: 200000, step: 1000, value: 50000 },
      { k: "c", label: "contact damping c [N·s/m]", min: 0, max: 200, step: 5, value: 30 },
      { k: "m", label: "Integrator", options: ["semi-implicit Euler", "explicit Euler"], value: "semi-implicit Euler" },
    ],
  }, draw);
  function draw() {
    const g = w.frame(), { ctx, c, H } = g;
    const dt = w.p.dt / 1000, k = w.p.k, cd = w.p.c, m = 1, gr = 9.81, T = 3;
    let x = 1, v = 0, maxPen = 0, blew = false; const hs = [], es = [];
    for (let t = 0; t <= T; t += dt) {
      const pen = -x, f = pen > 0 ? k * pen - cd * v : 0, a = -gr + f / m;
      if (w.p.m === "explicit Euler") { const nx = x + dt * v; v += dt * a; x = nx; } else { v += dt * a; x += dt * v; }
      if (pen > maxPen) maxPen = pen;
      const E = 0.5 * m * v * v + m * gr * x + (x < 0 ? 0.5 * k * x * x : 0);
      hs.push([t, x]); es.push([t, E]);
      if (!isFinite(x) || Math.abs(x) > 50) { blew = true; break; }
    }
    const v1 = KB.axes({ ...g, H: H * 0.6 }, [0, T], [-0.1, 1.6], { ylabel: "height [m]", bottom: 16 });
    ctx.save(); ctx.beginPath(); ctx.rect(v1.box.x, v1.box.y, v1.box.w, v1.box.h); ctx.clip();
    KB.path(ctx, v1, [[0, 0], [T, 0]], c.fg, 1);
    KB.path(ctx, v1, hs, c.line, 2); ctx.restore();
    ctx.save(); ctx.translate(0, H * 0.6);
    const emax = Math.max(15, ...es.map((e) => (isFinite(e[1]) ? e[1] : 0)).slice(0, 5000)) * 1.1;
    const v2 = KB.axes({ ...g, H: H * 0.4 }, [0, T], [0, Math.min(emax, 60)], { xlabel: "t [s]", ylabel: "energy [J]", top: 6 });
    ctx.save(); ctx.beginPath(); ctx.rect(v2.box.x, v2.box.y, v2.box.w, v2.box.h); ctx.clip();
    KB.path(ctx, v2, [[0, 9.81], [T, 9.81]], c.faint, 1, [4, 4]); KB.path(ctx, v2, es, c.amber, 2); ctx.restore();
    ctx.restore();
    const wn = Math.sqrt(k / m), period = (2 * Math.PI) / wn;
    w.say(blew ? `<b>The simulation exploded.</b> The contact spring rings with period ${(period * 1000).toFixed(1)} ms; a ${w.p.dt} ms step cannot follow it. Lower Δt, soften the contact, or use a stabler integrator.`
      : `contact period 2π/√(k/m) = <b>${(period * 1000).toFixed(1)} ms</b>, so about ${(period / dt).toFixed(0)} steps per contact oscillation · deepest penetration ${(maxPen * 1000).toFixed(1)} mm · ` +
        `energy should only fall (damping); any rise is numerical error from the step size or the integrator.`);
  }
});

/* Entropy of a robot's belief, and how much a measurement tells it.
 *   H(X) = −Σ p(x) log₂ p(x)   [bits]
 *   information gained by a measurement = H(prior) − H(posterior);  KL(posterior ‖ prior) = Σ q log₂(q/p)
 * A robot in a 1-D corridor with 3 doors. "Sense door" applies Bayes' rule; "Move" shifts and blurs the belief.
 */
KB.register("entropy-belief", (el) => {
  const N = 40, doors = [5, 12, 28];
  let truth = 12, bel = new Array(N).fill(1 / N), log = [];
  const w = KB.ui(el, {
    height: 280,
    caption: "Bars: the robot's belief over 40 corridor cells. Doors are shaded. The robot is really at the green marker.",
    controls: [
      { k: "hit", label: "door detector accuracy P(detect | door)", min: 0.5, max: 0.99, step: 0.01, value: 0.9 },
      { k: "fa", label: "false alarm rate P(detect | wall)", min: 0.01, max: 0.5, step: 0.01, value: 0.1 },
      { k: "sense", button: "Sense" }, { k: "move", button: "Move +1" }, { k: "reset", button: "Reset" },
    ],
    onButton(k) {
      const H0 = H(bel);
      if (k === "reset") { bel = new Array(N).fill(1 / N); truth = 12; log = []; }
      if (k === "move") {
        truth = (truth + 1) % N; const nb = new Array(N).fill(0);
        for (let i = 0; i < N; i++) { nb[(i + 1) % N] += 0.8 * bel[i]; nb[(i + 2) % N] += 0.1 * bel[i]; nb[i] += 0.1 * bel[i]; }
        bel = nb; log.push(`move: ${H0.toFixed(2)} → ${H(bel).toFixed(2)} bits (uncertainty grows)`);
      }
      if (k === "sense") {
        const atDoor = doors.includes(truth), z = Math.random() < (atDoor ? w.p.hit : w.p.fa);
        const prior = bel.slice();
        bel = bel.map((p, i) => p * (doors.includes(i) ? (z ? w.p.hit : 1 - w.p.hit) : (z ? w.p.fa : 1 - w.p.fa)));
        const s = bel.reduce((a, b) => a + b, 0); bel = bel.map((p) => p / s);
        const kl = bel.reduce((a, q, i) => a + (q > 0 ? q * Math.log2(q / prior[i]) : 0), 0);
        log.push(`sense "${z ? "door" : "no door"}": ${H0.toFixed(2)} → ${H(bel).toFixed(2)} bits, KL = ${kl.toFixed(2)} bits`);
      }
      if (log.length > 3) log.shift();
      draw();
    },
  }, draw);
  const H = (p) => -p.reduce((a, x) => a + (x > 0 ? x * Math.log2(x) : 0), 0);
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const top = Math.max(0.1, ...bel) * 1.15;
    const v = KB.axes(g, [0, N], [0, top], { xlabel: "corridor cell", ylabel: "P(x)", xstep: 5 });
    ctx.globalAlpha = 0.15; ctx.fillStyle = c.amber; doors.forEach((d) => ctx.fillRect(v.X(d), v.Y(top), v.X(1) - v.X(0), v.Y(0) - v.Y(top))); ctx.globalAlpha = 1;
    ctx.fillStyle = c.acc; bel.forEach((p, i) => ctx.fillRect(v.X(i) + 1, v.Y(p), v.X(1) - v.X(0) - 2, v.Y(0) - v.Y(p)));
    ctx.fillStyle = c.green; ctx.beginPath(); ctx.moveTo(v.X(truth + 0.5), v.Y(0) - 2); ctx.lineTo(v.X(truth + 0.5) - 6, v.Y(0) - 12); ctx.lineTo(v.X(truth + 0.5) + 6, v.Y(0) - 12); ctx.fill();
    const h = H(bel);
    w.say(`entropy H = <b>${h.toFixed(2)} bits</b> (uniform over 40 cells = ${Math.log2(N).toFixed(2)}; certain = 0) · that is like being unsure between about ${(2 ** h).toFixed(1)} equally likely cells` + (log.length ? `<br>${log.join("<br>")}` : "<br>Press Sense and Move a few times."));
  }
});

/* Histogram (grid Bayes) filter in a 1D corridor with doors.
 *   move:   bel⁻(x) = Σ_x' p(x | x', u) bel(x')        (shift and blur)
 *   sense:  bel(x)  = η p(z | x) bel⁻(x)               (multiply and normalise)
 * PythonRobotics Localization/histogram_filter does the same on a 2D grid.
 */
KB.register("histogram-filter", (el) => {
  const N = 40, DOORS = [3, 4, 11, 12, 25, 26, 33];
  const isDoor = (i) => DOORS.includes(((i % N) + N) % N);
  const w = KB.ui(el, {
    height: 260,
    controls: [
      { k: "hit", label: "Sensor right p(z correct)", min: 0.5, max: 0.99, step: 0.01, value: 0.85 },
      { k: "slip", label: "Motion blur (prob. to slip a cell)", min: 0, max: 0.4, step: 0.01, value: 0.1 },
      { k: "move", button: "Move 1 cell →" },
      { k: "sense", button: "Sense door?" },
      { k: "both", button: "Move + sense ×5" },
      { k: "reset", button: "Forget everything" },
    ],
    onButton: (b) => {
      if (b === "move") move(); else if (b === "sense") sense();
      else if (b === "both") for (let i = 0; i < 5; i++) { move(); sense(); }
      else reset();
      draw();
    },
  }, draw);
  let bel, pos, last, r = KB.rng(4);
  function reset() { bel = new Array(N).fill(1 / N); pos = 7; last = "start: uniform belief"; }
  function move() {
    const s = w.p.slip, out = new Array(N).fill(0);
    for (let i = 0; i < N; i++) { out[(i + 1) % N] += (1 - 2 * s) * bel[i]; out[i] += s * bel[i]; out[(i + 2) % N] += s * bel[i]; }
    bel = out;
    const u = r(); pos = (pos + (u < s ? 0 : u < 2 * s ? 2 : 1)) % N;
    last = "moved: belief shifted right and blurred";
  }
  function sense() {
    const truth = isDoor(pos), z = r() < w.p.hit ? truth : !truth;
    let sum = 0;
    bel = bel.map((b, i) => { const p = (isDoor(i) === z ? w.p.hit : 1 - w.p.hit) * b; sum += p; return p; }).map((b) => b / sum);
    last = `sensed: "${z ? "door" : "wall"}"${z !== truth ? " (a false reading!)" : ""}`;
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const L = 20, R = 10, cw = (W - L - R) / N, top = 20, base = H - 60;
    const bmax = Math.max(0.1, ...bel);
    for (let i = 0; i < N; i++) {
      const x = L + i * cw;
      ctx.fillStyle = isDoor(i) ? c.amber : c.grid; ctx.fillRect(x + 1, base + 10, cw - 2, 18);
      const h = (bel[i] / bmax) * (base - top);
      ctx.fillStyle = c.line; ctx.fillRect(x + 1, base - h, cw - 2, h);
    }
    ctx.fillStyle = c.muted; ctx.fillText("belief bel(x)", L, top - 6);
    ctx.fillText("corridor (orange = door)", L, base + 44);
    const rx = L + (pos + 0.5) * cw; KB.pose(ctx, KB.view({ x: 0, y: 0, w: W, h: H }, [0, W], [H, 0]), rx, base + 19, Math.PI / 2, c.acc, 8);
    ctx.fillStyle = c.acc; ctx.fillText("robot", rx - 12, base + 56);
    const best = bel.indexOf(Math.max(...bel));
    w.say(`${last} · most likely cell ${best} (p = ${bel[best].toFixed(2)}) · true cell ${pos}`);
  }
  reset();
});

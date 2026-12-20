/* Cache lines: update some fields of 64 particles stored as AoS, SoA or a linked list; count 64-byte lines fetched.
 * Usage: <div class="kb-widget" data-widget="cpp-cache-lines"></div>
 */
KB.register("cpp-cache-lines", (el) => {
  const P = 64, FIELDS = ["x", "y", "yaw", "weight", "vx", "vy", "age", "id"];
  const COL = ["#0891b2", "#3b82f6", "#7c3aed", "#f59e0b", "#22c55e", "#14b8a6", "#ec4899", "#94a3b8"];
  const TASKS = { "update weight only": ["weight"], "update x, y and yaw": ["x", "y", "yaw"], "update all 8 fields": FIELDS };
  const w = KB.ui(el, {
    height: 260,
    controls: [
      { k: "layout", label: "Layout", options: ["Array of structs (AoS)", "Struct of arrays (SoA)", "Linked list of nodes"] },
      { k: "task", label: "Loop does", options: Object.keys(TASKS) },
      { k: "run", button: "Run loop" },
    ],
    onChange: () => start(), onButton: () => start(),
  }, draw);
  let prog = 0, anim = null;
  const rng = KB.rng(11), perm = [...Array(64).keys()];
  for (let i = 63; i > 0; i--) { const j = Math.floor(rng() * (i + 1)); [perm[i], perm[j]] = [perm[j], perm[i]]; }
  function start() { prog = 0; if (anim) anim.stop(); anim = KB.loop(w, (dt) => { prog += dt * 40; draw(); return prog < P + 2; }); }

  // memory: array of lines, each 16 cells {f, p} ; returns lines and for each particle the (line, cell) of each field
  function memory() {
    const L = w.p.layout, lines = [], where = [];
    if (L.startsWith("Array")) {
      for (let l = 0; l < 32; l++) lines.push(Array.from({ length: 16 }, (_, k) => ({ f: k % 8, p: l * 2 + (k >> 3) })));
      for (let p = 0; p < P; p++) where.push(FIELDS.map((_, f) => [p >> 1, (p & 1) * 8 + f]));
    } else if (L.startsWith("Struct")) {
      for (let f = 0; f < 8; f++) for (let q = 0; q < 4; q++) lines.push(Array.from({ length: 16 }, (_, k) => ({ f, p: q * 16 + k })));
      for (let p = 0; p < P; p++) where.push(FIELDS.map((_, f) => [f * 4 + (p >> 4), p & 15]));
    } else {
      for (let l = 0; l < 64; l++) lines.push(Array.from({ length: 16 }, (_, k) => (k < 8 ? { f: k, p: perm.indexOf(l) } : k === 8 ? { f: -2 } : { f: -1 })));
      for (let p = 0; p < P; p++) where.push(FIELDS.map((_, f) => [perm[p], f]));
    }
    return { lines, where };
  }

  function draw() {
    const g = w.frame(), { ctx, W, c } = g, { lines, where } = memory();
    const need = TASKS[w.p.task].map((n) => FIELDS.indexOf(n)), done = Math.min(P, Math.floor(prog));
    const fetched = new Set(), touched = new Set();
    for (let p = 0; p < done; p++) need.forEach((f) => { const [l, k] = where[p][f]; fetched.add(l); touched.add(l + ":" + k); });
    const rowsPerCol = 16, cols = Math.ceil(lines.length / rowsPerCol);
    const cs = Math.max(4, Math.min(10, (W - 30 - (cols - 1) * 14) / (cols * 16))), rh = cs + 2;
    lines.forEach((line, l) => {
      const col = Math.floor(l / rowsPerCol), row = l % rowsPerCol, x0 = 14 + col * (16 * cs + 14), y0 = 14 + row * rh;
      line.forEach((cell, k) => {
        const x = x0 + k * cs;
        if (cell.f < 0) { ctx.fillStyle = cell.f === -2 ? c.faint : c.grid; ctx.globalAlpha = cell.f === -2 ? 0.6 : 0.5; ctx.fillRect(x, y0, cs - 1, cs); ctx.globalAlpha = 1; return; }
        const useful = touched.has(l + ":" + k);
        ctx.fillStyle = COL[cell.f]; ctx.globalAlpha = useful ? 1 : fetched.has(l) ? 0.35 : 0.12;
        ctx.fillRect(x, y0, cs - 1, cs); ctx.globalAlpha = 1;
      });
      if (fetched.has(l)) { ctx.strokeStyle = c.red; ctx.lineWidth = 1.2; ctx.strokeRect(x0 - 1, y0 - 1, 16 * cs + 1, cs + 2); }
    });
    const ly = 14 + rowsPerCol * rh + 18;
    FIELDS.forEach((f, i) => { ctx.fillStyle = COL[i]; ctx.fillRect(14 + i * 62, ly - 8, 9, 9); ctx.fillStyle = c.muted; ctx.fillText(f, 27 + i * 62, ly); });
    if (w.p.layout.startsWith("Linked")) { ctx.fillStyle = c.faint; ctx.fillRect(14 + 8 * 62, ly - 8, 9, 9); ctx.fillStyle = c.muted; ctx.fillText("next ptr", 27 + 8 * 62, ly); }
    const usefulB = touched.size * 4, fetchedB = fetched.size * 64;
    w.say(`particles processed ${done}/${P} · cache lines fetched <b>${fetched.size}</b> (${fetchedB} B) · bytes actually used ${usefulB} B · efficiency ${fetchedB ? Math.round(100 * usefulB / fetchedB) : 0} %` +
      (w.p.layout.startsWith("Linked") ? " · every line is at a random address, so the prefetcher cannot help: each is a likely miss." : ""));
  }
  start();
});

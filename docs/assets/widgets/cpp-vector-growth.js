/* std::vector growth: size vs capacity, reallocation copies, iterator invalidation, and reserve().
 * Usage: <div class="kb-widget" data-widget="cpp-vector-growth"></div>
 */
KB.register("cpp-vector-growth", (el) => {
  const MAXN = 64;
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "growth", label: "Growth factor", options: ["2x (libstdc++, libc++)", "1.5x (MSVC)"] },
      { k: "reserve", label: "reserve() before the loop", min: 0, max: 64, step: 1, value: 0 },
      { k: "push", button: "push_back" },
      { k: "push10", button: "push_back x10" },
      { k: "hold", button: "Hold iterator to [0]" },
      { k: "reset", button: "Reset" },
    ],
    onChange: () => reset(),
    onButton: (b) => {
      if (b === "reset") reset();
      else if (b === "hold") { if (v.size) { it = { gen: v.gen }; flash = "iter"; } draw(); }
      else { for (let i = 0; i < (b === "push10" ? 10 : 1); i++) push(); draw(); }
    },
  }, draw);
  let v, it, ghost, costs, flash;
  function reset() {
    v = { size: 0, cap: w.p.reserve, gen: 0, addr: 0x5a10, allocs: w.p.reserve ? 1 : 0, copies: 0 };
    it = null; ghost = null; costs = []; flash = null; draw();
  }
  function push() {
    if (v.size >= MAXN) return;
    let cost = 1;
    if (v.size === v.cap) {
      const two = w.p.growth.startsWith("2");
      const nc = Math.min(MAXN, v.cap === 0 ? 1 : Math.max(v.cap + 1, two ? v.cap * 2 : Math.floor(v.cap * 1.5)));
      ghost = { cap: v.cap, size: v.size, addr: v.addr };
      v.copies += v.size; cost += v.size; v.cap = nc; v.gen++; v.allocs++;
      v.addr += 0x40 + v.cap * 12;
    } else ghost = null;
    v.size++; costs.push(cost);
  }
  function hex(a) { return "0x7f" + a.toString(16).padStart(6, "0"); }
  function draw() {
    if (!v) return;
    const g = w.frame(), { ctx, W, c } = g;
    const cw = Math.min(22, (W - 40) / Math.max(16, v.cap, ghost ? ghost.cap : 0));
    const row = (y, cap, size, label, alpha, dead) => {
      ctx.globalAlpha = alpha;
      ctx.fillStyle = c.muted; ctx.fillText(label, 14, y - 6);
      for (let i = 0; i < cap; i++) {
        const x = 14 + i * cw;
        if (i < size) { ctx.fillStyle = dead ? c.faint : c.line; ctx.fillRect(x + 1, y, cw - 2, 22); }
        else { ctx.strokeStyle = c.faint; ctx.lineWidth = 1; ctx.strokeRect(x + 1.5, y + 0.5, cw - 3, 21); }
      }
      ctx.globalAlpha = 1;
    };
    if (ghost) {
      row(40, ghost.cap, ghost.size, `old block ${hex(ghost.addr)} (freed after copying ${ghost.size})`, 0.55, true);
      ctx.strokeStyle = c.amber; ctx.lineWidth = 1;
      for (let i = 0; i < ghost.size; i++) { ctx.beginPath(); ctx.moveTo(14 + i * cw + cw / 2, 62); ctx.lineTo(14 + i * cw + cw / 2, 92); ctx.stroke(); }
    }
    row(100, v.cap, v.size, `data() = ${hex(v.addr)}   size ${v.size} / capacity ${v.cap}`, 1);
    if (it) {
      const valid = it.gen === v.gen, x = 14 + cw / 2;
      ctx.fillStyle = valid ? c.green : c.red; ctx.beginPath(); ctx.moveTo(x, 128); ctx.lineTo(x - 6, 140); ctx.lineTo(x + 6, 140); ctx.fill();
      ctx.fillText(valid ? "auto it = v.begin();  valid" : "it now points into freed memory: invalidated!", x + 10, 140);
    }
    // cost per push chart
    const N = costs.length, show = costs.slice(-48), maxc = Math.max(4, ...show);
    const top = 178, h = 100, bw = (W - 60) / 48;
    ctx.fillStyle = c.muted; ctx.fillText("work per push_back (1 write + elements copied)", 40, top - 4);
    ctx.strokeStyle = c.grid; ctx.beginPath(); ctx.moveTo(40, top + h); ctx.lineTo(W - 14, top + h); ctx.stroke();
    show.forEach((k, i) => { const bh = (k / maxc) * h; ctx.fillStyle = k > 1 ? c.red : c.line; ctx.fillRect(40 + i * bw, top + h - bh, Math.max(1, bw - 2), bh); });
    ctx.fillStyle = c.muted; ctx.fillText(maxc, 20, top + 8); ctx.fillText("0", 26, top + h);
    w.say(`pushes ${N} · allocations ${v.allocs} · elements copied ${v.copies} · wasted capacity ${v.cap - v.size}` +
      (N && v.copies === 0 ? " · <b>no reallocation: timing is flat</b>" : ""));
  }
  reset();
});

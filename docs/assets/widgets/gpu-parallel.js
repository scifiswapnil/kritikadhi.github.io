/* Why GPUs help perception: the same small operation on every element (pixel, point, ray, rollout).
 * Each square is one work item, for example transforming one lidar point. A CPU runs a few at a time, very fast each;
 * a GPU runs thousands at once, each a bit slower, after paying a fixed cost to copy data and launch.
 *   t_cpu ≈ N · t_item / cores,     t_gpu ≈ t_launch + t_copy(N) + N · t_item_gpu / lanes
 */
KB.register("gpu-parallel", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "Left: a CPU with a few cores. Right: a GPU with thousands of lanes. Squares light up as work items finish. Press Run.",
    controls: [
      { k: "n", label: "work items N (points, pixels, rollouts)", min: 1, max: 6, step: 0.1, value: 5 },
      { k: "cores", label: "CPU cores", min: 1, max: 32, step: 1, value: 8 },
      { k: "copy", check: true, label: "data starts in CPU memory (count the copy)", value: true },
      { k: "run", button: "Run" },
    ],
    onButton() { t = 0; if (!loop || !loop.running) loop = KB.loop(w, (dt) => { t += dt; draw(); return t < 4; }); },
  }, draw);
  let t = 99, loop = null;
  function times() {
    const N = Math.round(10 ** w.p.n), tItem = 20e-9, lanes = 4096, tGpuItem = 60e-9, launch = 20e-6, copy = w.p.copy ? N * 16 / 10e9 : 0;
    const cpu = (N * tItem) / w.p.cores, gpu = launch + copy + Math.ceil(N / lanes) * tGpuItem;
    return { N, cpu, gpu };
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const { N, cpu, gpu } = times(), anim = 3, slow = Math.max(cpu, gpu), frac = (x) => Math.min(1, t / anim / (x / slow));
    const panels = [["CPU", cpu, c.line, 0], ["GPU", gpu, c.green, W / 2]];
    const cells = 400, cols = 20;
    panels.forEach(([name, tm, col, x0]) => {
      const done = Math.floor(frac(tm) * cells), cw = (W / 2 - 30) / cols;
      ctx.fillStyle = c.fg; ctx.font = "13px Inter, sans-serif"; ctx.fillText(`${name}: ${fmtT(tm)}`, x0 + 12, 20); ctx.font = "11px Inter, sans-serif";
      for (let i = 0; i < cells; i++) {
        const r = Math.floor(i / cols), q = i % cols;
        ctx.fillStyle = i < done ? col : c.grid; ctx.fillRect(x0 + 12 + q * cw, 30 + r * cw * 0.55, cw - 2, cw * 0.55 - 2);
      }
    });
    ctx.fillStyle = c.muted; ctx.fillText(`each square ≈ ${Math.max(1, Math.round(N / cells)).toLocaleString()} work items`, 12, H - 8);
    w.say(`N = ${N.toLocaleString()} items · CPU ${fmtT(cpu)} vs GPU ${fmtT(gpu)} → GPU is <b>${(cpu / gpu).toFixed(1)}×</b> ${cpu > gpu ? "faster" : "slower"} · ` +
      (cpu > gpu ? "Large, uniform work: the GPU's thousands of lanes win easily." : "Small jobs lose: launch and copy overheads dominate. Batch work, or keep the data on the GPU from sensor to result."));
  }
  const fmtT = (s) => (s < 1e-3 ? (s * 1e6).toFixed(0) + " µs" : (s * 1e3).toFixed(2) + " ms");
});

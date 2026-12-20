/* Ownership stepper: stack variables, heap objects, reference counts, leaks and cycles, line by line.
 * Usage: <div class="kb-widget" data-widget="cpp-ownership"></div>
 */
KB.register("cpp-ownership", (el) => {
  // stack: [name, type, target|null, kind]  kind: own | borrow | weak
  // heap:  {id: [label, strong|null, weak, state, links]}  state: live | freed | leak ; links: [[to, kind]]
  const S = {
    "unique_ptr and move": {
      code: ["auto lidar = std::make_unique<Lidar>(3);", "use(*lidar);            // borrow", "auto owner = std::move(lidar);", "// lidar is now nullptr", "}  // owner leaves scope"],
      steps: [
        { l: 0, st: [["lidar", "unique_ptr", "L", "own"]], h: { L: ["Lidar (port 3)", null, 0, "live", []] }, n: "One owner. make_unique allocates and hands the pointer straight to lidar." },
        { l: 1, st: [["lidar", "unique_ptr", "L", "own"], ["l", "const Lidar&", "L", "borrow"]], h: { L: ["Lidar (port 3)", null, 0, "live", []] }, n: "use() borrows by reference: no ownership change, no cost." },
        { l: 2, st: [["lidar", "unique_ptr", null, "own"], ["owner", "unique_ptr", "L", "own"]], h: { L: ["Lidar (port 3)", null, 0, "live", []] }, n: "std::move transfers ownership. Copying a unique_ptr would not compile." },
        { l: 4, st: [], h: { L: ["Lidar (port 3)", null, 0, "freed", []] }, n: "owner's destructor runs ~Lidar(): the port is closed. No delete written anywhere." },
      ],
    },
    "shared_ptr reference count": {
      code: ["auto map = std::make_shared<Map>();", "auto planner_view = map;", "{ auto viz = map;", "}", "map.reset();", "}  // planner_view leaves scope"],
      steps: [
        { l: 0, st: [["map", "shared_ptr", "M", "own"]], h: { M: ["Map (200 MB)", 1, 0, "live", []] }, n: "Count = 1." },
        { l: 1, st: [["map", "shared_ptr", "M", "own"], ["planner_view", "shared_ptr", "M", "own"]], h: { M: ["Map (200 MB)", 2, 0, "live", []] }, n: "Copying a shared_ptr bumps the atomic count." },
        { l: 2, st: [["map", "shared_ptr", "M", "own"], ["planner_view", "shared_ptr", "M", "own"], ["viz", "shared_ptr", "M", "own"]], h: { M: ["Map (200 MB)", 3, 0, "live", []] }, n: "Three owners." },
        { l: 3, st: [["map", "shared_ptr", "M", "own"], ["planner_view", "shared_ptr", "M", "own"]], h: { M: ["Map (200 MB)", 2, 0, "live", []] }, n: "viz left its scope: count back to 2." },
        { l: 4, st: [["map", "shared_ptr", null, "own"], ["planner_view", "shared_ptr", "M", "own"]], h: { M: ["Map (200 MB)", 1, 0, "live", []] }, n: "reset() gives up map's share. Still alive: planner_view owns it." },
        { l: 5, st: [], h: { M: ["Map (200 MB)", 0, 0, "freed", []] }, n: "Last owner gone, count hits 0, the map is freed." },
      ],
    },
    "raw new, early return (leak)": {
      code: ["Lidar* p = new Lidar(3);", "if (!p->ok()) return;   // early exit", "delete p;"],
      steps: [
        { l: 0, st: [["p", "Lidar*", "L", "own"]], h: { L: ["Lidar (port 3)", null, 0, "live", []] }, n: "A raw pointer. Nothing will free this automatically." },
        { l: 1, st: [], h: { L: ["Lidar (port 3)", null, 0, "leak", []] }, n: "ok() was false, the function returned. p is gone, the Lidar and its port are leaked forever. With unique_ptr this cannot happen." },
      ],
    },
    "shared_ptr cycle (leak)": {
      code: ["auto planner = std::make_shared<Planner>();", "auto map = std::make_shared<MapNode>();", "planner->map_ = map;", "map->planner_ = planner;     // shared_ptr back-link", "}  // main's pointers leave scope"],
      steps: [
        { l: 0, st: [["planner", "shared_ptr", "P", "own"]], h: { P: ["Planner", 1, 0, "live", []] }, n: "" },
        { l: 1, st: [["planner", "shared_ptr", "P", "own"], ["map", "shared_ptr", "M", "own"]], h: { P: ["Planner", 1, 0, "live", []], M: ["MapNode", 1, 0, "live", []] }, n: "" },
        { l: 2, st: [["planner", "shared_ptr", "P", "own"], ["map", "shared_ptr", "M", "own"]], h: { P: ["Planner", 1, 0, "live", [["M", "own"]]], M: ["MapNode", 2, 0, "live", []] }, n: "The planner owns the map." },
        { l: 3, st: [["planner", "shared_ptr", "P", "own"], ["map", "shared_ptr", "M", "own"]], h: { P: ["Planner", 2, 0, "live", [["M", "own"]]], M: ["MapNode", 2, 0, "live", [["P", "own"]]] }, n: "And the map owns the planner. A cycle." },
        { l: 4, st: [], h: { P: ["Planner", 1, 0, "leak", [["M", "own"]]], M: ["MapNode", 1, 0, "leak", [["P", "own"]]] }, n: "Both counts stop at 1, never 0. Neither destructor runs: leaked." },
      ],
    },
    "weak_ptr breaks the cycle": {
      code: ["auto planner = std::make_shared<Planner>();", "auto map = std::make_shared<MapNode>();", "planner->map_ = map;", "map->planner_ = planner;     // weak_ptr back-link", "}  // main's pointers leave scope"],
      steps: [
        { l: 0, st: [["planner", "shared_ptr", "P", "own"]], h: { P: ["Planner", 1, 0, "live", []] }, n: "" },
        { l: 1, st: [["planner", "shared_ptr", "P", "own"], ["map", "shared_ptr", "M", "own"]], h: { P: ["Planner", 1, 0, "live", []], M: ["MapNode", 1, 0, "live", []] }, n: "" },
        { l: 2, st: [["planner", "shared_ptr", "P", "own"], ["map", "shared_ptr", "M", "own"]], h: { P: ["Planner", 1, 0, "live", [["M", "own"]]], M: ["MapNode", 2, 0, "live", []] }, n: "" },
        { l: 3, st: [["planner", "shared_ptr", "P", "own"], ["map", "shared_ptr", "M", "own"]], h: { P: ["Planner", 1, 1, "live", [["M", "own"]]], M: ["MapNode", 2, 0, "live", [["P", "weak"]]] }, n: "The back-link is weak: it watches the planner without owning it. Strong count stays 1." },
        { l: 4, st: [], h: { P: ["Planner", 0, 1, "freed", []], M: ["MapNode", 0, 0, "freed", []] }, n: "planner hits 0 and is destroyed; that drops its map_, so the map hits 0 too. Everything freed." },
      ],
    },
  };
  const w = KB.ui(el, {
    height: 330,
    controls: [
      { k: "sc", label: "Scenario", options: Object.keys(S) },
      { k: "back", button: "◀ Back" },
      { k: "step", button: "Step ▶" },
      { k: "restart", button: "Restart" },
    ],
    onChange: () => { i = 0; draw(); },
    onButton: (b) => {
      const n = S[w.p.sc].steps.length;
      i = b === "restart" ? 0 : b === "back" ? Math.max(0, i - 1) : Math.min(n - 1, i + 1); draw();
    },
  }, draw);
  let i = 0;

  function draw() {
    const g = w.frame(), { ctx, W, c } = g, sc = S[w.p.sc], s = sc.steps[i];
    ctx.font = "11.5px 'JetBrains Mono', monospace";
    sc.code.forEach((ln, k) => {
      const y = 8 + k * 17;
      if (k === s.l) { ctx.fillStyle = c.line; ctx.globalAlpha = 0.18; ctx.fillRect(10, y, W - 20, 17); ctx.globalAlpha = 1; }
      ctx.fillStyle = k === s.l ? c.fg : c.faint; ctx.fillText(ln, 18, y + 12);
    });
    const top = 8 + sc.code.length * 17 + 22;
    ctx.font = "11px Inter, sans-serif"; ctx.fillStyle = c.muted;
    ctx.fillText("STACK", 14, top - 6); ctx.fillText("HEAP", W * 0.56, top - 6);
    const ids = Object.keys(s.h), hp = {};
    ids.forEach((id, k) => { hp[id] = { x: W * 0.56, y: top + k * 64, w: W * 0.4, h: 48 }; });
    // heap boxes
    ids.forEach((id) => {
      const [label, strong, weak, state] = s.h[id], b = hp[id];
      const col = state === "leak" ? c.red : state === "freed" ? c.faint : c.acc;
      ctx.globalAlpha = state === "freed" ? 0.45 : 1;
      ctx.strokeStyle = col; ctx.lineWidth = state === "leak" ? 2.5 : 1.5; ctx.setLineDash(state === "freed" ? [4, 4] : []);
      ctx.beginPath(); ctx.roundRect(b.x, b.y, b.w, b.h, 6); ctx.stroke(); ctx.setLineDash([]);
      ctx.fillStyle = c.fg; ctx.font = "12px Inter, sans-serif"; ctx.fillText(label, b.x + 10, b.y + 19);
      ctx.font = "11px Inter, sans-serif"; ctx.fillStyle = col;
      const cnt = strong === null ? "single owner" : `use_count ${strong}` + (weak ? ` · weak ${weak}` : "");
      ctx.fillText(state === "leak" ? "LEAKED · " + cnt : state === "freed" ? "freed" : cnt, b.x + 10, b.y + 37);
      ctx.globalAlpha = 1;
    });
    // heap -> heap links
    ids.forEach((id) => (s.h[id][4] || []).forEach(([to, kind]) => {
      const a = hp[id], b = hp[to]; if (!b) return;
      const down = b.y > a.y, x = a.x + a.w - (down ? 24 : 90);
      arrow(ctx, x, down ? a.y + a.h : a.y, x, down ? b.y : b.y + b.h, kind === "weak" ? c.amber : c.acc, kind === "weak");
      ctx.fillStyle = kind === "weak" ? c.amber : c.acc; ctx.fillText(kind === "weak" ? "weak" : "owns", down ? x + 5 : x - 34, Math.min(a.y, b.y) + a.h + 12);
    }));
    // stack
    s.st.forEach(([name, type, to, kind], k) => {
      const y = top + k * 38, bw = W * 0.36;
      ctx.strokeStyle = c.line; ctx.lineWidth = 1.5; ctx.beginPath(); ctx.roundRect(14, y, bw, 30, 5); ctx.stroke();
      ctx.font = "11.5px 'JetBrains Mono', monospace"; ctx.fillStyle = c.fg; ctx.fillText(name, 22, y + 19);
      ctx.font = "10.5px Inter, sans-serif"; ctx.fillStyle = c.muted; ctx.fillText(to ? type : type + " (null)", 22 + ctx.measureText(name).width + 70, y + 19);
      if (to && hp[to]) arrow(ctx, 14 + bw, y + 15, hp[to].x, hp[to].y + 24, kind === "borrow" ? c.green : c.line, kind !== "own");
    });
    if (!s.st.length) { ctx.fillStyle = c.faint; ctx.fillText("(scope ended: stack frame popped)", 14, top + 18); }
    w.say(`step ${i + 1} / ${sc.steps.length} · ${s.n || ""}<br><span style="color:${c.line}">━</span> owns &nbsp; <span style="color:${c.green}">┅</span> borrows &nbsp; <span style="color:${c.amber}">┅</span> weak`);
  }
  function arrow(ctx, x0, y0, x1, y1, col, dash) {
    ctx.strokeStyle = col; ctx.lineWidth = 1.5; ctx.setLineDash(dash ? [5, 4] : []);
    ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke(); ctx.setLineDash([]);
    const a = Math.atan2(y1 - y0, x1 - x0);
    ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x1 - 8 * Math.cos(a - 0.4), y1 - 8 * Math.sin(a - 0.4)); ctx.lineTo(x1 - 8 * Math.cos(a + 0.4), y1 - 8 * Math.sin(a + 0.4)); ctx.fill();
  }
});

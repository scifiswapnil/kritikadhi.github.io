/* Behaviour tree and finite state machine (after PythonRobotics MissionPlanning/BehaviorTree and StateMachine).
 * Behaviour tree tick rules:
 *   Sequence (→): tick children left to right, stop at the first that is not SUCCESS, return its status.
 *   Fallback (?): tick children left to right, stop at the first that is not FAILURE, return its status.
 *   Actions return RUNNING while busy, then SUCCESS or FAILURE. Conditions return SUCCESS or FAILURE at once.
 */
KB.register("behavior-tree", (el) => {
  const w = KB.ui(el, {
    height: 320,
    controls: [
      { k: "mode", label: "Show", options: ["Behaviour tree", "State machine"], value: "Behaviour tree" },
      { k: "battery", check: true, label: "World: battery OK", value: true },
      { k: "door", check: true, label: "World: door open", value: false },
      { k: "lock", check: true, label: "World: door is locked", value: false },
      { k: "tick", button: "Tick" },
      { k: "reset", button: "Reset" },
      { k: "e1", button: "Event: new task" },
      { k: "e2", button: "Event: arrived" },
      { k: "e3", button: "Event: battery low" },
      { k: "e4", button: "Event: charged" },
    ],
    onChange: () => draw(),
    onButton: (b) => {
      if (b === "reset") { init(); }
      else if (b === "tick") tick(tree);
      else fire({ e1: "new task", e2: "arrived", e3: "battery low", e4: "charged" }[b]);
      draw();
    },
  }, draw);
  let tree, log = [], ticks = 0, sm = "Idle", smLog = [];
  const T = (type, name, kids = [], fn = null) => ({ type, name, kids, fn, status: null, busy: 0 });
  function init() {
    const act = (name, dur, ok = () => true, effect = () => {}) => T("action", name, [], (n) => { n.busy++; if (n.busy < dur) return "RUNNING"; n.busy = 0; if (!ok()) return "FAILURE"; effect(); return "SUCCESS"; });
    const cond = (name, f) => T("cond", name, [], () => (f() ? "SUCCESS" : "FAILURE"));
    tree = T("fallback", "?", [
      T("sequence", "→ deliver", [
        cond("Battery OK?", () => w.p.battery),
        T("fallback", "? reach room", [cond("Door open?", () => w.p.door), act("Open door", 2, () => !w.p.lock, () => w.set("door", true))]),
        act("Move to room", 3),
        act("Drop package", 1),
      ]),
      T("sequence", "→ recharge", [cond("Battery low?", () => !w.p.battery), act("Go charge", 3, () => true, () => w.set("battery", true))]),
      act("Ask for help", 1),
    ]);
    log = []; ticks = 0;
  }
  function reset(n) { n.status = null; n.kids.forEach(reset); }
  function run(n) {
    if (n.type === "action" || n.type === "cond") return (n.status = n.fn(n));
    for (const k of n.kids) {
      const s = run(k);
      if (n.type === "sequence" && s !== "SUCCESS") return (n.status = s);
      if (n.type === "fallback" && s !== "FAILURE") return (n.status = s);
    }
    return (n.status = n.type === "sequence" ? "SUCCESS" : "FAILURE");
  }
  function tick() { reset(tree); ticks++; const s = run(tree); log.unshift(`tick ${ticks}: root → ${s}`); log = log.slice(0, 3); }
  const SM = { Idle: { "new task": "Navigating", "battery low": "Charging" }, Navigating: { arrived: "Delivering", "battery low": "Charging" },
    Delivering: { arrived: "Idle", "battery low": "Charging" }, Charging: { charged: "Idle" } };
  function fire(e) { const nx = SM[sm][e]; smLog.unshift(nx ? `${sm} --${e}--> ${nx}` : `"${e}" ignored in ${sm}`); smLog = smLog.slice(0, 3); if (nx) sm = nx; }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const col = (s) => (s === "SUCCESS" ? c.green : s === "FAILURE" ? c.red : s === "RUNNING" ? c.amber : c.faint);
    w.el.querySelectorAll("[data-b^=e]").forEach((b) => (b.style.display = w.p.mode === "State machine" ? "" : "none"));
    w.el.querySelectorAll("[data-b=tick],[data-b=reset]").forEach((b) => (b.style.display = w.p.mode === "State machine" ? "none" : ""));
    if (w.p.mode === "State machine") {
      const pos = { Idle: [0.2, 0.3], Navigating: [0.7, 0.3], Delivering: [0.7, 0.75], Charging: [0.2, 0.75] }, R = 44;
      const P = (s) => [pos[s][0] * W, pos[s][1] * H];
      ctx.lineWidth = 1.5; ctx.font = "11px Inter, sans-serif";
      Object.entries(SM).forEach(([a, tr]) => Object.entries(tr).forEach(([e, b], k) => {
        const [x1, y1] = P(a), [x2, y2] = P(b), ang = Math.atan2(y2 - y1, x2 - x1), off = 10;
        const sx = x1 + R * Math.cos(ang) + off * Math.sin(ang), sy = y1 + R * Math.sin(ang) - off * Math.cos(ang), ex = x2 - R * Math.cos(ang) + off * Math.sin(ang), ey = y2 - R * Math.sin(ang) - off * Math.cos(ang);
        ctx.strokeStyle = c.faint; ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(ex, ey); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(ex, ey); ctx.lineTo(ex - 8 * Math.cos(ang - 0.4), ey - 8 * Math.sin(ang - 0.4)); ctx.lineTo(ex - 8 * Math.cos(ang + 0.4), ey - 8 * Math.sin(ang + 0.4)); ctx.fillStyle = c.faint; ctx.fill();
        ctx.fillStyle = c.muted; ctx.fillText(e, (sx + ex) / 2 + 14 * Math.sin(ang) - 20, (sy + ey) / 2 - 14 * Math.cos(ang) + 4);
      }));
      Object.keys(SM).forEach((s) => { const [x, y] = P(s); ctx.beginPath(); ctx.arc(x, y, R, 0, 2 * Math.PI); ctx.fillStyle = s === sm ? c.line : c.card; ctx.fill(); ctx.strokeStyle = c.line; ctx.stroke();
        ctx.fillStyle = s === sm ? c.card : c.fg; ctx.font = "600 12px Inter, sans-serif"; ctx.fillText(s, x - ctx.measureText(s).width / 2, y + 4); ctx.font = "11px Inter, sans-serif"; });
      w.say(`current state: <b>${sm}</b> · ${smLog.join(" · ") || "press an event button"}`);
      return;
    }
    // lay out the tree: leaves spread evenly, parents centred over their children
    let leaf = 0; const nodes = [];
    const place = (n, depth) => { if (!n.kids.length) { n.x = leaf++; } else { n.kids.forEach((k) => place(k, depth + 1)); n.x = (n.kids[0].x + n.kids[n.kids.length - 1].x) / 2; } n.d = depth; nodes.push(n); };
    place(tree, 0);
    const X = (x) => 20 + ((x + 0.5) / leaf) * (W - 40), Y = (d) => 30 + d * ((H - 60) / 3), bw = Math.min(110, (W - 40) / leaf - 8), bh = 34;
    nodes.forEach((n) => n.kids.forEach((k) => { ctx.strokeStyle = k.status ? col(k.status) : c.faint; ctx.lineWidth = k.status ? 2 : 1; ctx.beginPath(); ctx.moveTo(X(n.x), Y(n.d) + bh / 2); ctx.lineTo(X(k.x), Y(k.d) - bh / 2); ctx.stroke(); }));
    nodes.forEach((n) => {
      const x = X(n.x) - bw / 2, y = Y(n.d) - bh / 2;
      ctx.fillStyle = c.card; ctx.strokeStyle = col(n.status); ctx.lineWidth = n.status ? 2.5 : 1.2;
      if (n.type === "cond") { ctx.beginPath(); ctx.ellipse(x + bw / 2, y + bh / 2, bw / 2, bh / 2, 0, 0, 2 * Math.PI); ctx.fill(); ctx.stroke(); }
      else { ctx.fillRect(x, y, bw, bh); ctx.strokeRect(x, y, bw, bh); }
      ctx.fillStyle = c.fg; ctx.font = (n.type === "sequence" || n.type === "fallback" ? "600 " : "") + "11px Inter, sans-serif";
      const label = n.name; ctx.fillText(label, x + bw / 2 - ctx.measureText(label).width / 2, y + bh / 2 + 2);
      if (n.status) { ctx.font = "9px Inter, sans-serif"; ctx.fillStyle = col(n.status); ctx.fillText(n.status, x + bw / 2 - ctx.measureText(n.status).width / 2, y + bh - 3); }
    });
    ctx.font = "11px Inter, sans-serif";
    w.say(`<span style="color:${c.green}">■</span> success &nbsp; <span style="color:${c.red}">■</span> failure &nbsp; <span style="color:${c.amber}">■</span> running &nbsp; ellipse = condition, box = action · ${log.join(" · ") || "press Tick"}`);
  }
  init();
});

/* A ROS 2 computation graph: nodes exchange messages on topics. Dots are messages in flight.
 *   QoS reliable:    lost packets are re-sent, so every message arrives, but late ones queue up (latency grows)
 *   QoS best effort: lost packets are simply gone, latency stays low; right for high-rate sensor streams
 *   history depth:   how many unsent messages a publisher or subscriber keeps; older ones are dropped
 */
KB.register("ros-graph", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "A small robot's graph. Ovals are nodes, arrows are topics. Raise packet loss on the Wi-Fi link to the operator laptop and compare QoS settings.",
    controls: [
      { k: "qos", label: "QoS of /scan → laptop", options: ["best effort", "reliable"], value: "best effort" },
      { k: "loss", label: "Wi-Fi packet loss [%]", min: 0, max: 60, step: 1, value: 20 },
      { k: "rate", label: "/scan rate [Hz]", min: 2, max: 40, step: 1, value: 10 },
      { k: "depth", label: "history depth (KEEP_LAST)", min: 1, max: 20, step: 1, value: 5 },
      { k: "go", button: "Pause / play" },
    ],
    onButton() { running = !running; if (running) start(); },
  }, null);
  const N = { lidar: [0.1, 0.25, "lidar_driver"], slam: [0.42, 0.25, "slam"], nav: [0.42, 0.72, "nav2"], ctrl: [0.75, 0.72, "base_controller"], rviz: [0.85, 0.22, "rviz2 (laptop)"], imu: [0.1, 0.72, "imu_driver"] };
  const E = [
    { a: "lidar", b: "slam", t: "/scan", wifi: false }, { a: "lidar", b: "rviz", t: "/scan (Wi-Fi)", wifi: true },
    { a: "slam", b: "nav", t: "/map, /tf", wifi: false }, { a: "imu", b: "nav", t: "/imu", wifi: false }, { a: "nav", b: "ctrl", t: "/cmd_vel", wifi: false },
  ];
  let running = true, t = 0, msgs = [], stats = { sent: 0, got: 0, lost: 0, dropped: 0, lat: [] }, queue = [], nextPub = 0, loop = null;
  const rnd = KB.rng(9);
  function start() { loop = KB.loop(w, step); }
  function step(dt) {
    if (!running) return false;
    t += dt; const p = w.p;
    if (t >= nextPub) {
      nextPub = t + 1 / p.rate;
      E.forEach((e, i) => { if (e.wifi) { stats.sent++; queue.push({ born: t }); if (queue.length > p.depth) { queue.shift(); stats.dropped++; } } else msgs.push({ e: i, s: 0, born: t, ok: true }); });
    }
    // the Wi-Fi link sends one queued message at a time
    if (queue.length && !msgs.some((m) => E[m.e].wifi && m.s < 1)) {
      const m = queue[0];
      const lost = rnd() < p.loss / 100;
      if (p.qos === "reliable") { msgs.push({ e: 1, s: 0, born: m.born, ok: !lost, retry: lost }); if (!lost) queue.shift(); }
      else { queue.shift(); msgs.push({ e: 1, s: 0, born: m.born, ok: !lost }); }
    }
    msgs.forEach((m) => { m.s += dt * (E[m.e].wifi ? 3 : 2.2); });
    msgs = msgs.filter((m) => {
      if (m.s < 1) return true;
      if (E[m.e].wifi) { if (m.ok) { stats.got++; stats.lat.push(t - m.born); if (stats.lat.length > 40) stats.lat.shift(); } else if (!m.retry) stats.lost++; }
      return false;
    });
    draw();
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const P = (k) => [N[k][0] * W, N[k][1] * H];
    E.forEach((e) => {
      const [x1, y1] = P(e.a), [x2, y2] = P(e.b);
      ctx.strokeStyle = e.wifi ? c.amber : c.faint; ctx.lineWidth = 2; ctx.setLineDash(e.wifi ? [6, 4] : []);
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke(); ctx.setLineDash([]);
      const a = Math.atan2(y2 - y1, x2 - x1), ex = x2 - 48 * Math.cos(a), ey = y2 - 18 * Math.sin(a);
      ctx.fillStyle = e.wifi ? c.amber : c.faint; ctx.beginPath(); ctx.moveTo(ex, ey); ctx.lineTo(ex - 9 * Math.cos(a - 0.4), ey - 9 * Math.sin(a - 0.4)); ctx.lineTo(ex - 9 * Math.cos(a + 0.4), ey - 9 * Math.sin(a + 0.4)); ctx.fill();
      ctx.fillStyle = c.muted; ctx.fillText(e.t, (x1 + x2) / 2 + 4, (y1 + y2) / 2 - 6);
    });
    msgs.forEach((m) => {
      const e = E[m.e], [x1, y1] = P(e.a), [x2, y2] = P(e.b), x = x1 + (x2 - x1) * m.s, y = y1 + (y2 - y1) * m.s;
      if (!m.ok && m.s > 0.5) { ctx.fillStyle = c.red; ctx.fillText("✕", x - 4, y + 4); return; }
      ctx.beginPath(); ctx.arc(x, y, 4, 0, 2 * Math.PI); ctx.fillStyle = e.wifi ? c.amber : c.line; ctx.fill();
    });
    Object.keys(N).forEach((k) => {
      const [x, y] = P(k), label = N[k][2], tw = ctx.measureText(label).width + 18;
      ctx.fillStyle = c.card; ctx.strokeStyle = c.acc; ctx.lineWidth = 1.5;
      ctx.beginPath(); ctx.ellipse(x, y, tw / 2, 15, 0, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
      ctx.fillStyle = c.fg; ctx.fillText(label, x - tw / 2 + 9, y + 4);
    });
    const lat = stats.lat.length ? stats.lat.reduce((s, x) => s + x, 0) / stats.lat.length : 0;
    w.say(`laptop /scan: sent ${stats.sent}, received ${stats.got}, lost in the air ${stats.lost}, dropped from a full queue ${stats.dropped} · mean age on arrival <b>${(lat * 1000).toFixed(0)} ms</b> · ` +
      (w.p.qos === "reliable" ? "Reliable re-sends every loss, so nothing is lost in the air, but messages wait in the queue: data arrives old, and when the queue fills the oldest are dropped anyway." : "Best effort never waits: losses are gone, but what arrives is fresh. Sensor data usually wants this."));
  }
  start();
});

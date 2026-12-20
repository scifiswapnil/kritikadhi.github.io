/* Analytic inverse kinematics of a 2-link planar arm (after PythonRobotics ArmNavigation/two_joint_arm_to_point_control).
 *   cos θ2 = (x² + y² − l1² − l2²) / (2 l1 l2),   θ2 = ± acos(...)
 *   θ1 = atan2(y, x) − atan2(l2 sin θ2, l1 + l2 cos θ2)
 * The joints then move toward the solution with proportional control: θ̇ = Kp (θ* − θ).
 */
KB.register("ik-2link", (el) => {
  const w = KB.ui(el, {
    height: 330,
    caption: "Click or drag to move the target (red).",
    controls: [
      { k: "l1", label: "Upper arm l1 [m]", min: 0.3, max: 1.5, step: 0.05, value: 1 },
      { k: "l2", label: "Forearm l2 [m]", min: 0.3, max: 1.5, step: 0.05, value: 0.8 },
      { k: "kp", label: "Joint gain Kp [1/s]", min: 0.5, max: 15, step: 0.5, value: 4 },
      { k: "elbow", label: "Elbow", options: ["down (θ2 > 0)", "up (θ2 < 0)"], value: "down (θ2 > 0)" },
    ],
    onChange: () => start(),
  }, null);
  let tgt = [1.1, 0.9], th = [0, 0], view, anim, sol = null, trace = [];
  const fk = (t) => { const e = [w.p.l1 * Math.cos(t[0]), w.p.l1 * Math.sin(t[0])]; return [e, [e[0] + w.p.l2 * Math.cos(t[0] + t[1]), e[1] + w.p.l2 * Math.sin(t[0] + t[1])]]; };
  function ik(x, y, sign) {
    const { l1, l2 } = w.p, c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2);
    if (Math.abs(c2) > 1) return null;
    const t2 = sign * Math.acos(c2), t1 = Math.atan2(y, x) - Math.atan2(l2 * Math.sin(t2), l1 + l2 * Math.cos(t2));
    return [t1, t2];
  }
  function start() {
    const sign = w.p.elbow.startsWith("down") ? 1 : -1;
    sol = ik(tgt[0], tgt[1], sign); trace = [];
    if (anim) anim.stop();
    anim = KB.loop(w, (dt) => {
      if (!sol) { draw(); return false; }
      const d0 = KB.wrap(sol[0] - th[0]), d1 = KB.wrap(sol[1] - th[1]);
      th = [th[0] + w.p.kp * d0 * Math.max(dt, 0.016), th[1] + w.p.kp * d1 * Math.max(dt, 0.016)];
      trace.push(fk(th)[1]); draw();
      return Math.abs(d0) + Math.abs(d1) > 1e-3;
    });
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g, R = w.p.l1 + w.p.l2, r = Math.abs(w.p.l1 - w.p.l2);
    view = KB.axes(g, [-3, 3], [-1.6, 3], { equal: true, nolabels: true });
    ctx.fillStyle = "rgba(8,145,178,.07)"; ctx.beginPath(); ctx.arc(view.X(0), view.Y(0), R * view.s, 0, 2 * Math.PI); ctx.arc(view.X(0), view.Y(0), r * view.s, 0, 2 * Math.PI, true); ctx.fill();
    const other = ik(tgt[0], tgt[1], w.p.elbow.startsWith("down") ? -1 : 1);
    if (other) { const [e, h] = fk(other); KB.path(ctx, view, [[0, 0], e, h], c.faint, 3, [6, 4]); }
    KB.path(ctx, view, trace, c.acc, 1.5);
    const [e, h] = fk(th); KB.path(ctx, view, [[0, 0], e, h], c.line, 6);
    [[0, 0], e, h].forEach((p) => KB.dot(ctx, view, p[0], p[1], 5, c.fg));
    KB.dot(ctx, view, tgt[0], tgt[1], 7, sol ? c.red : c.amber);
    const deg = (v) => ((v * 180) / Math.PI).toFixed(1);
    w.say(sol ? `θ* = (${deg(sol[0])}°, ${deg(sol[1])}°) · current θ = (${deg(th[0])}°, ${deg(th[1])}°) · dashed = the other elbow solution · shaded = reachable workspace`
      : `<b>target out of reach</b>: it must lie between ${r.toFixed(2)} m and ${R.toFixed(2)} m from the base`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => { if (kind === "down" || kind === "drag") { tgt = [x, y]; start(); } });
  start();
});

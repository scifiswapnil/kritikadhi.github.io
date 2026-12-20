/* Unicycle kinematics and the move-to-pose controller (after PythonRobotics PathTracking/move_to_pose).
 *   ẋ = v cos θ,  ẏ = v sin θ,  θ̇ = ω       (differential drive: v = (v_r + v_l)/2, ω = (v_r − v_l)/b)
 * In polar coordinates relative to the goal (ρ distance, α bearing error, β final heading error):
 *   v = K_ρ ρ,   ω = K_α α + K_β β      stable if K_ρ > 0, K_β < 0, K_α > K_ρ
 */
KB.register("move-to-pose", (el) => {
  const w = KB.ui(el, {
    height: 330,
    caption: "Drag the goal (red). Eight robots start around it and each runs the same controller.",
    controls: [
      { k: "kr", label: "K_ρ (distance gain)", min: 0.1, max: 3, step: 0.05, value: 0.9 },
      { k: "ka", label: "K_α (bearing gain)", min: 0, max: 8, step: 0.1, value: 1.5 },
      { k: "kb", label: "K_β (final heading gain)", min: -3, max: 1, step: 0.05, value: -0.3 },
      { k: "gth", label: "Goal heading [deg]", min: -180, max: 180, step: 5, value: 45 },
    ],
  }, draw);
  let goal = [0, 0], view, drag = false;
  function sim(x0) {
    let [x, y, th] = x0; const pts = [[x, y]], dt = 0.02, gt = (w.p.gth * Math.PI) / 180;
    for (let k = 0; k < 1500; k++) {
      const dx = goal[0] - x, dy = goal[1] - y, rho = Math.hypot(dx, dy);
      const alpha = KB.wrap(Math.atan2(dy, dx) - th), beta = KB.wrap(gt - th - alpha);
      let v = w.p.kr * rho, om = w.p.ka * alpha + w.p.kb * beta;
      if (Math.abs(alpha) > Math.PI / 2) v = -v;   // goal is behind: back up (as in PythonRobotics)
      v = Math.max(-2, Math.min(2, v)); om = Math.max(-4, Math.min(4, om));
      x += v * Math.cos(th) * dt; y += v * Math.sin(th) * dt; th += om * dt; pts.push([x, y]);
      if (rho < 0.01 && Math.abs(KB.wrap(gt - th)) < 0.02) break;
    }
    return { pts, end: [x, y, th] };
  }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    view = KB.axes(g, [-6, 6], [-4.5, 4.5], { equal: true, nolabels: true });
    let worst = 0, okc = 0;
    for (let k = 0; k < 8; k++) {
      const a = (k * Math.PI) / 4, x0 = [goal[0] + 3.5 * Math.cos(a), goal[1] + 3.5 * Math.sin(a), a + Math.PI / 3];
      const r = sim(x0); KB.path(ctx, view, r.pts, k % 2 ? c.line : c.acc, 1.8);
      KB.pose(ctx, view, x0[0], x0[1], x0[2], k % 2 ? c.line : c.acc, 9, false);
      const err = Math.hypot(r.end[0] - goal[0], r.end[1] - goal[1]); worst = Math.max(worst, err); if (err < 0.05) okc++;
    }
    KB.pose(ctx, view, goal[0], goal[1], (w.p.gth * Math.PI) / 180, c.red, 13);
    const stable = w.p.kr > 0 && w.p.kb < 0 && w.p.ka - w.p.kr > 0;
    w.say(`${okc}/8 robots reached the goal pose · worst final distance ${worst.toFixed(2)} m · gains ${stable ? "satisfy" : "<b>violate</b>"} the stability condition K_ρ &gt; 0, K_β &lt; 0, K_α &gt; K_ρ`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => {
    if (kind === "down") drag = Math.hypot(x - goal[0], y - goal[1]) < 1;
    else if (kind === "drag" && drag) { goal = [x, y]; draw(); } else if (kind === "up") drag = false;
  });
});

/* Jacobian-based inverse kinematics for an n-link planar arm (after PythonRobotics
 * ArmNavigation/n_joint_arm_to_point_control). The Jacobian maps joint speeds to hand speed, ṗ = J(q) q̇.
 * Each step nudges the joints to shrink the hand error e = p_target − p(q):
 *   transpose  Δq = α Jᵀ e      pseudo-inverse  Δq = J⁺ e      damped LS  Δq = Jᵀ (J Jᵀ + λ² I)⁻¹ e
 * The ellipse at the hand shows how fast the hand can move in each direction for unit joint speeds.
 */
KB.register("jacobian-ik", (el) => {
  const w = KB.ui(el, {
    height: 340,
    caption: "Click or drag to move the target.",
    controls: [
      { k: "n", label: "Number of links", min: 2, max: 8, step: 1, value: 4 },
      { k: "method", label: "Update rule", options: ["Damped least squares", "Pseudo-inverse", "Jacobian transpose"], value: "Damped least squares" },
      { k: "lam", label: "Damping λ (DLS)", min: 0.01, max: 1, step: 0.01, value: 0.1 },
      { k: "ellipse", check: true, label: "Show manipulability ellipse", value: true },
    ],
    onChange: (k) => { if (k === "n") q = new Array(w.p.n).fill(0.3); run(); },
  }, null);
  let q = new Array(4).fill(0.3), tgt = [1.0, 1.2], view, anim, its = 0;
  const L = () => 2.2 / w.p.n;
  function fk(q) { const pts = [[0, 0]]; let a = 0, x = 0, y = 0; q.forEach((t) => { a += t; x += L() * Math.cos(a); y += L() * Math.sin(a); pts.push([x, y]); }); return pts; }
  function jac(q) { const pts = fk(q), e = pts[pts.length - 1]; return [q.map((_, i) => -(e[1] - pts[i][1])), q.map((_, i) => e[0] - pts[i][0])]; }
  function step() {
    const pts = fk(q), p = pts[pts.length - 1], e = [tgt[0] - p[0], tgt[1] - p[1]], J = jac(q), JT = KB.M.T(J);
    let dq;
    if (w.p.method === "Jacobian transpose") { const Je = KB.M.flat(KB.M.mul(J, KB.M.mul(JT, KB.M.col(e)))); const a = (e[0] * Je[0] + e[1] * Je[1]) / (Je[0] ** 2 + Je[1] ** 2 || 1); dq = KB.M.flat(KB.M.mul(JT, KB.M.col(e))).map((v) => a * v); }
    else { const lam = w.p.method === "Pseudo-inverse" ? 1e-6 : w.p.lam; const A = KB.M.add(KB.M.mul(J, JT), KB.M.eye(2, lam * lam)); dq = KB.M.flat(KB.M.mul(JT, KB.M.mul(KB.M.inv(A), KB.M.col(e)))); }
    const mx = Math.max(...dq.map(Math.abs)); if (mx > 0.2) dq = dq.map((v) => (v * 0.2) / mx);
    q = q.map((t, i) => t + dq[i]); its++;
    return Math.hypot(...e);
  }
  function run() { its = 0; if (anim) anim.stop(); anim = KB.loop(w, () => { let err = 0; for (let k = 0; k < 2; k++) err = step(); draw(err); return err > 1e-4 && its < 600; }); }
  function draw(err = 0) {
    const g = w.frame(), { ctx, c } = g;
    view = KB.axes(g, [-2.6, 2.6], [-1.2, 2.6], { equal: true, nolabels: true });
    ctx.strokeStyle = c.grid; ctx.beginPath(); ctx.arc(view.X(0), view.Y(0), 2.2 * view.s, 0, 2 * Math.PI); ctx.stroke();
    const pts = fk(q), e = pts[pts.length - 1], J = jac(q), JJ = KB.M.mul(J, KB.M.T(J));
    if (w.p.ellipse) KB.ellipse(ctx, view, e[0], e[1], KB.M.scale(JJ, 0.15), c.acc, 1, 0.15);
    KB.path(ctx, view, pts, c.line, 5);
    pts.forEach((p) => KB.dot(ctx, view, p[0], p[1], 4, c.fg));
    KB.dot(ctx, view, tgt[0], tgt[1], 7, c.red);
    const manip = Math.sqrt(Math.max(0, JJ[0][0] * JJ[1][1] - JJ[0][1] ** 2));
    w.say(`${w.p.method}: iteration ${its} · hand error ${err.toFixed(4)} m · manipulability √det(JJᵀ) = ${manip.toFixed(3)}${manip < 0.02 ? " <b>(near a singularity)</b>" : ""}`);
  }
  w.canvas.classList.add("kb-draggable");
  KB.pointer(w.canvas, () => view, (kind, x, y) => { if (kind === "down" || kind === "drag") { tgt = [x, y]; run(); } });
  run();
});

/* Forward kinematics of a 4-joint arm with Denavit-Hartenberg parameters (after PythonRobotics
 * ArmNavigation/n_joint_arm_3d). Each joint contributes one transform:
 *   ᶦ⁻¹Tᵢ = Rot_z(θᵢ) · Trans_z(dᵢ) · Trans_x(aᵢ) · Rot_x(αᵢ),    ⁰T₄ = ⁰T₁ ¹T₂ ²T₃ ³T₄
 * Drag the picture to turn the camera.
 */
KB.register("fk-arm", (el) => {
  const DH = [ // [d, a, alpha]
    [0.35, 0, Math.PI / 2], [0, 0.45, 0], [0, 0.4, 0], [0, 0.15, 0]];
  const w = KB.ui(el, {
    height: 340,
    caption: "Drag the drawing to orbit the camera. Red, green and blue arrows are each joint's x, y and z axes.",
    controls: [
      { k: "t1", label: "θ1 base yaw [deg]", min: -180, max: 180, step: 1, value: 30 },
      { k: "t2", label: "θ2 shoulder [deg]", min: -90, max: 180, step: 1, value: 45 },
      { k: "t3", label: "θ3 elbow [deg]", min: -150, max: 150, step: 1, value: -60 },
      { k: "t4", label: "θ4 wrist [deg]", min: -150, max: 150, step: 1, value: -30 },
      { k: "frames", check: true, label: "Show joint frames", value: true },
    ],
  }, draw);
  let yaw = -0.7, pitch = 0.45, last = null;
  const mul = (A, B) => A.map((r) => B[0].map((_, j) => r.reduce((s, a, k) => s + a * B[k][j], 0)));
  const dh = (th, d, a, al) => { const ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(al), sa = Math.sin(al);
    return [[ct, -st * ca, st * sa, a * ct], [st, ct * ca, -ct * sa, a * st], [0, sa, ca, d], [0, 0, 0, 1]]; };
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const th = [w.p.t1, w.p.t2, w.p.t3, w.p.t4].map((d) => (d * Math.PI) / 180);
    let T = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]; const Ts = [T];
    DH.forEach(([d, a, al], i) => { T = mul(T, dh(th[i], d, a, al)); Ts.push(T); });
    const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch), S = Math.min(W, H) * 0.55, ox = W / 2, oy = H * 0.72;
    const P = (p) => { const x1 = cy * p[0] - sy * p[1], y1 = sy * p[0] + cy * p[1]; return [ox + S * x1, oy - S * (cp * p[2] - sp * y1)]; };
    // floor grid
    ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
    for (let k = -1; k <= 1.0001; k += 0.25) { let a = P([k, -1, 0]), b = P([k, 1, 0]); ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke(); a = P([-1, k, 0]); b = P([1, k, 0]); ctx.beginPath(); ctx.moveTo(...a); ctx.lineTo(...b); ctx.stroke(); }
    // links
    const pts = Ts.map((M) => [M[0][3], M[1][3], M[2][3]]);
    ctx.strokeStyle = c.line; ctx.lineWidth = 7; ctx.lineCap = "round"; ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(...P(p)) : ctx.moveTo(...P(p)))); ctx.stroke(); ctx.lineCap = "butt";
    // shadow on the floor
    ctx.strokeStyle = c.faint; ctx.lineWidth = 2; ctx.setLineDash([4, 4]); ctx.beginPath(); pts.forEach((p, i) => (i ? ctx.lineTo(...P([p[0], p[1], 0])) : ctx.moveTo(...P([p[0], p[1], 0])))); ctx.stroke(); ctx.setLineDash([]);
    pts.forEach((p) => { const [x, y] = P(p); ctx.beginPath(); ctx.arc(x, y, 5, 0, 2 * Math.PI); ctx.fillStyle = c.fg; ctx.fill(); });
    if (w.p.frames) Ts.forEach((M) => { const o = [M[0][3], M[1][3], M[2][3]];
      [[0, c.red], [1, c.green], [2, "#3b82f6"]].forEach(([k, col]) => { const e = [o[0] + 0.1 * M[0][k], o[1] + 0.1 * M[1][k], o[2] + 0.1 * M[2][k]]; ctx.strokeStyle = col; ctx.lineWidth = 2; ctx.beginPath(); ctx.moveTo(...P(o)); ctx.lineTo(...P(e)); ctx.stroke(); }); });
    const e = pts[pts.length - 1];
    const R = T, pitchEE = Math.atan2(R[2][0], Math.hypot(R[0][0], R[1][0]));
    w.say(`end effector p = (${e.map((v) => v.toFixed(3)).join(", ")}) m · tool pitch ${(pitchEE * 180 / Math.PI).toFixed(0)}° · ` +
      `⁰T₄ row 1: [${R[0].map((v) => v.toFixed(2)).join(", ")}]`);
  }
  w.canvas.style.cursor = "grab";
  w.canvas.addEventListener("pointerdown", (e) => { last = [e.clientX, e.clientY]; w.canvas.setPointerCapture(e.pointerId); });
  w.canvas.addEventListener("pointermove", (e) => { if (!last) return; yaw += (e.clientX - last[0]) * 0.01; pitch = Math.max(-0.2, Math.min(1.4, pitch + (e.clientY - last[1]) * 0.01)); last = [e.clientX, e.clientY]; draw(); });
  w.canvas.addEventListener("pointerup", () => (last = null));
});

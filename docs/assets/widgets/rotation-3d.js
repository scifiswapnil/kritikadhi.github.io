/* One orientation, four ways to write it: Euler angles (ZYX yaw-pitch-roll), rotation matrix,
 * quaternion and axis-angle.
 *   R = Rz(ψ) Ry(θ) Rx(φ),   q = [cos(α/2), sin(α/2) n],   R = I + sin α [n]× + (1 − cos α)[n]×²
 * At pitch ±90° yaw and roll turn about the same axis: gimbal lock. Drag to orbit the camera.
 */
KB.register("rotation-3d", (el) => {
  const w = KB.ui(el, {
    height: 340,
    caption: "Thin axes: the world frame. Thick axes: the body frame (red x forward, green y left, blue z up). The grey box is the robot. Drag to orbit.",
    controls: [
      { k: "yaw", label: "yaw ψ about z [deg]", min: -180, max: 180, step: 1, value: 30 },
      { k: "pitch", label: "pitch θ about y [deg]", min: -90, max: 90, step: 1, value: 20 },
      { k: "roll", label: "roll φ about x [deg]", min: -180, max: 180, step: 1, value: 0 },
      { k: "axis", check: true, label: "Show rotation axis", value: true },
    ],
  }, draw);
  let camYaw = -0.9, camPitch = 0.35, last = null;
  const d2r = Math.PI / 180, M = KB.M;
  const Rx = (a) => [[1, 0, 0], [0, Math.cos(a), -Math.sin(a)], [0, Math.sin(a), Math.cos(a)]];
  const Ry = (a) => [[Math.cos(a), 0, Math.sin(a)], [0, 1, 0], [-Math.sin(a), 0, Math.cos(a)]];
  const Rz = (a) => [[Math.cos(a), -Math.sin(a), 0], [Math.sin(a), Math.cos(a), 0], [0, 0, 1]];
  function quat(R) {
    const t = R[0][0] + R[1][1] + R[2][2]; let w0, x, y, z;
    if (t > 0) { const s = Math.sqrt(t + 1) * 2; w0 = s / 4; x = (R[2][1] - R[1][2]) / s; y = (R[0][2] - R[2][0]) / s; z = (R[1][0] - R[0][1]) / s; }
    else if (R[0][0] > R[1][1] && R[0][0] > R[2][2]) { const s = Math.sqrt(1 + R[0][0] - R[1][1] - R[2][2]) * 2; w0 = (R[2][1] - R[1][2]) / s; x = s / 4; y = (R[0][1] + R[1][0]) / s; z = (R[0][2] + R[2][0]) / s; }
    else if (R[1][1] > R[2][2]) { const s = Math.sqrt(1 + R[1][1] - R[0][0] - R[2][2]) * 2; w0 = (R[0][2] - R[2][0]) / s; x = (R[0][1] + R[1][0]) / s; y = s / 4; z = (R[1][2] + R[2][1]) / s; }
    else { const s = Math.sqrt(1 + R[2][2] - R[0][0] - R[1][1]) * 2; w0 = (R[1][0] - R[0][1]) / s; x = (R[0][2] + R[2][0]) / s; y = (R[1][2] + R[2][1]) / s; z = s / 4; }
    if (w0 < 0) { w0 = -w0; x = -x; y = -y; z = -z; }
    return [w0, x, y, z];
  }
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const R = M.mul(M.mul(Rz(w.p.yaw * d2r), Ry(w.p.pitch * d2r)), Rx(w.p.roll * d2r));
    const cy = Math.cos(camYaw), sy = Math.sin(camYaw), cp = Math.cos(camPitch), sp = Math.sin(camPitch);
    const wide = W >= 640, S = Math.min(wide ? W * 0.55 : W, H) * 0.38, ox = wide ? W * 0.36 : W / 2, oy = H * 0.55;
    const P = (p) => { const x1 = cy * p[0] - sy * p[1], y1 = sy * p[0] + cy * p[1]; return [ox + S * x1, oy - S * (cp * p[2] - sp * y1)]; };
    const line = (a, b, col, wd, dash) => { ctx.strokeStyle = col; ctx.lineWidth = wd; ctx.setLineDash(dash || []); ctx.beginPath(); ctx.moveTo(...P(a)); ctx.lineTo(...P(b)); ctx.stroke(); ctx.setLineDash([]); };
    // ground grid
    for (let k = -1; k <= 1.001; k += 0.5) { line([k, -1, -0.6], [k, 1, -0.6], c.grid, 1); line([-1, k, -0.6], [1, k, -0.6], c.grid, 1); }
    const cols = [c.red, c.green, "#3b82f6"], names = ["x", "y", "z"];
    // world axes
    for (let i = 0; i < 3; i++) { const e = [0, 0, 0]; e[i] = 1.25; line([0, 0, 0], e, cols[i], 1, [3, 3]); ctx.fillStyle = cols[i]; ctx.fillText(names[i] + "w", ...P(e)); }
    // box (robot body) with faces sorted back to front
    const hx = 0.55, hy = 0.32, hz = 0.12, V = [];
    for (const sx of [-1, 1]) for (const syy of [-1, 1]) for (const sz of [-1, 1]) V.push(M.flat(M.mul(R, M.col([sx * hx, syy * hy, sz * hz]))));
    const faces = [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]];
    const depth = (p) => -(sy * p[0] + cy * p[1]) * cp - sp * p[2];
    faces.map((f) => ({ f, d: f.reduce((s, i) => s + depth(V[i]), 0) })).sort((a, b) => b.d - a.d).forEach(({ f }, k) => {
      ctx.beginPath(); f.forEach((i, j) => (j ? ctx.lineTo(...P(V[i])) : ctx.moveTo(...P(V[i])))); ctx.closePath();
      ctx.fillStyle = c.faint; ctx.globalAlpha = 0.25 + 0.08 * k; ctx.fill(); ctx.globalAlpha = 1; ctx.strokeStyle = c.muted; ctx.lineWidth = 1; ctx.stroke();
    });
    // body axes = columns of R
    for (let i = 0; i < 3; i++) { const e = [R[0][i], R[1][i], R[2][i]]; line([0, 0, 0], e, cols[i], 3.5); ctx.fillStyle = cols[i]; ctx.fillText(names[i] + "b", ...P(e)); }
    // axis-angle
    const q = quat(R), ang = 2 * Math.acos(Math.min(1, q[0])), sn = Math.sqrt(1 - Math.min(1, q[0] * q[0]));
    const n = sn > 1e-6 ? [q[1] / sn, q[2] / sn, q[3] / sn] : [0, 0, 1];
    if (w.p.axis && ang > 1e-3) { line(n.map((x) => -1.1 * x), n.map((x) => 1.1 * x), c.acc, 2, [6, 4]); ctx.fillStyle = c.acc; ctx.fillText("n", ...P(n.map((x) => 1.15 * x))); }
    // matrix panel (beside the drawing on wide screens, in the readout on phones)
    const mtxt = `R = [${R.map((r) => r.map((x) => x.toFixed(2)).join(", ")).join("; ")}] · q = [${q.map((x) => x.toFixed(3)).join(", ")}] · axis n = [${n.map((x) => x.toFixed(2)).join(", ")}], angle ${(ang / d2r).toFixed(1)}°<br>`;
    if (wide) {
    const px = W * 0.7, f = (x) => (x >= 0 ? " " : "") + x.toFixed(3);
    ctx.font = "12px JetBrains Mono, monospace"; ctx.fillStyle = c.fg;
    ctx.fillText("R = Rz(ψ)·Ry(θ)·Rx(φ)", px, 30);
    R.forEach((r, i) => { r.forEach((x, j) => { ctx.fillStyle = cols[j]; ctx.fillText(f(x), px + j * 62, 52 + i * 18); }); });
    ctx.fillStyle = c.muted; ctx.fillText("columns = body axes in world", px, 112);
    ctx.fillStyle = c.fg;
    ctx.fillText(`q = [${q.map((x) => x.toFixed(3)).join(", ")}]`.replace(/, /g, ","), px - 4, 145);
    ctx.fillText(`axis n = [${n.map((x) => x.toFixed(2)).join(",")}]`, px, 168);
    ctx.fillText(`angle α = ${(ang / d2r).toFixed(1)}°`, px, 186);
    ctx.fillText(`det R = ${(R[0][0] * (R[1][1] * R[2][2] - R[1][2] * R[2][1]) - R[0][1] * (R[1][0] * R[2][2] - R[1][2] * R[2][0]) + R[0][2] * (R[1][0] * R[2][1] - R[1][1] * R[2][0])).toFixed(3)}`, px, 204);
    }
    ctx.font = "11px Inter, sans-serif";
    const lock = Math.abs(Math.abs(w.p.pitch) - 90) < 0.5;
    w.say((wide ? "" : mtxt) + (lock ? `<b>Gimbal lock.</b> At pitch ±90° the yaw and roll sliders turn the box about the same axis. Move one and then the other: you lose a degree of freedom. The quaternion and matrix are still fine; only the three-angle description broke.`
      : `Rotate the box and watch: the quaternion always has length 1, det R is always +1, and any orientation is a single turn of α about one axis n (Euler's rotation theorem).`));
  }
  w.canvas.style.cursor = "grab";
  w.canvas.addEventListener("pointerdown", (e) => { last = [e.clientX, e.clientY]; w.canvas.setPointerCapture(e.pointerId); });
  w.canvas.addEventListener("pointermove", (e) => { if (!last) return; camYaw += (e.clientX - last[0]) * 0.01; camPitch = Math.max(-0.3, Math.min(1.4, camPitch + (e.clientY - last[1]) * 0.01)); last = [e.clientX, e.clientY]; draw(); });
  w.canvas.addEventListener("pointerup", () => (last = null));
});

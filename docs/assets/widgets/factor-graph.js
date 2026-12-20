/* Factor graph for a tiny 1D SLAM problem: 5 poses on a line, 2 landmarks.
 * Every factor is a linear Gaussian measurement, so MAP estimation is one linear least-squares solve:
 *   x* = argmin Σ ||A_k x - b_k||²  ->  (AᵀA) x = Aᵀb,   Λ = AᵀA (information matrix).
 * The widget draws the graph with each variable at its estimate (± 1σ), the sparsity of Λ, and the
 * sparsity of its Cholesky factor under a chosen elimination order, so fill-in is visible.
 */
KB.register("factor-graph", (el) => {
  const NAMES = ["x0", "x1", "x2", "x3", "x4", "l1", "l2"];
  const TRUE = [0, 1, 2, 3, 4, 1.5, 3.5];
  const ORDERS = {
    "Landmarks first": [5, 6, 0, 1, 2, 3, 4],
    "Poses first": [0, 1, 2, 3, 4, 5, 6],
    "Along the path (x0, l1, x1, ...)": [0, 5, 1, 2, 6, 3, 4],
  };
  const w = KB.ui(el, {
    height: 470,
    controls: [
      { k: "prior", check: true, label: "Prior on x0", value: true },
      { k: "odo", check: true, label: "Odometry factors", value: true },
      { k: "lm", check: true, label: "Landmark factors", value: true },
      { k: "loop", check: true, label: "Loop closure x0–x4", value: false },
      { k: "order", label: "Elimination order", options: Object.keys(ORDERS), value: "Landmarks first" },
      { k: "noise", label: "Odometry noise σ [m]", min: 0.05, max: 0.5, step: 0.01, value: 0.2 },
    ],
  }, draw);

  function factors() {
    const r = KB.rng(7), f = [], so = w.p.noise;
    if (w.p.prior) f.push({ kind: "prior", vars: [0], coef: [1], z: 0, s: 0.05 });
    if (w.p.odo) for (let i = 0; i < 4; i++) f.push({ kind: "odo", vars: [i, i + 1], coef: [-1, 1], z: 1 + so * r.normal(), s: so });
    if (w.p.lm) [[0, 5], [1, 5], [2, 5], [2, 6], [3, 6], [4, 6]].forEach(([i, j]) =>
      f.push({ kind: "lm", vars: [i, j], coef: [-1, 1], z: TRUE[j] - TRUE[i] + 0.04 * r.normal(), s: 0.1 }));
    if (w.p.loop) f.push({ kind: "loop", vars: [0, 4], coef: [-1, 1], z: 4 + 0.02 * r.normal(), s: 0.05 });
    return f;
  }

  function solve(fs) {
    const n = 7, L = KB.M.zeros(n, n), eta = new Array(n).fill(0);
    fs.forEach((f) => {
      const wgt = 1 / (f.s * f.s);
      f.vars.forEach((a, ia) => {
        eta[a] += f.coef[ia] * wgt * f.z;
        f.vars.forEach((b, ib) => { L[a][b] += f.coef[ia] * f.coef[ib] * wgt; });
      });
    });
    // Cholesky in the chosen order, tracking fill-in and rank.
    const ord = ORDERS[w.p.order], P = ord.map((i) => ord.map((j) => L[i][j]));
    const R = KB.M.zeros(n, n); let rankOK = true;
    const scale = Math.max(...P.map((row, i) => row[i]), 1);
    for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) {
      let s = P[i][j]; for (let k = 0; k < j; k++) s -= R[i][k] * R[j][k];
      if (i === j) { if (s < 1e-9 * scale) { rankOK = false; R[i][i] = 0; } else R[i][i] = Math.sqrt(s); }
      else R[i][j] = R[j][j] ? s / R[j][j] : 0;
    }
    // Which variables are connected to the anchor (prior or a chain to it)?
    const reach = new Set(); if (w.p.prior) reach.add(0);
    let grow = true; while (grow) { grow = false; fs.forEach((f) => { if (f.vars.some((v) => reach.has(v))) f.vars.forEach((v) => { if (!reach.has(v)) { reach.add(v); grow = true; } }); }); }
    let x = null, sig = null;
    if (rankOK) {
      const C = KB.M.inv(L);
      x = KB.M.flat(KB.M.mul(C, KB.M.col(eta)));
      sig = C.map((row, i) => Math.sqrt(Math.max(0, row[i])));
    }
    return { L, P, R, ord, x, sig, rankOK, reach };
  }

  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const fs = factors(), S = solve(fs);
    // ---- top: the factor graph, variables placed at their estimates ----
    const topH = 230;
    const v = KB.view({ x: 30, y: 10, w: W - 60, h: topH - 20 }, [-0.6, 4.6], [-0.4, 1.4]);
    ctx.strokeStyle = c.grid; ctx.lineWidth = 1;
    for (let m = 0; m <= 4; m++) { ctx.beginPath(); ctx.moveTo(v.X(m), v.Y(-0.3)); ctx.lineTo(v.X(m), v.Y(1.3)); ctx.stroke(); ctx.fillStyle = c.faint; ctx.fillText(m + " m", v.X(m) - 8, v.Y(-0.3) + 12); }
    const pos = (i) => {
      const xv = S.x ? S.x[i] : TRUE[i];
      return [xv, i < 5 ? 0.25 : 1.0];
    };
    const colorOf = { prior: c.fg, odo: c.line, lm: c.acc, loop: c.red };
    fs.forEach((f) => {
      const pts = f.vars.map(pos);
      let fx, fy;
      if (f.kind === "prior") { fx = pts[0][0] - 0.35; fy = pts[0][1]; }
      else if (f.kind === "loop") { fx = (pts[0][0] + pts[1][0]) / 2; fy = -0.15; }
      else { fx = (pts[0][0] + pts[1][0]) / 2; fy = (pts[0][1] + pts[1][1]) / 2 + (f.kind === "odo" ? 0 : 0); }
      ctx.strokeStyle = colorOf[f.kind]; ctx.lineWidth = 1.4;
      pts.forEach((p) => { ctx.beginPath(); ctx.moveTo(v.X(fx), v.Y(fy)); ctx.lineTo(v.X(p[0]), v.Y(p[1])); ctx.stroke(); });
      ctx.fillStyle = colorOf[f.kind]; ctx.fillRect(v.X(fx) - 4, v.Y(fy) - 4, 8, 8);
    });
    NAMES.forEach((nm, i) => {
      const [px, py] = pos(i);
      if (S.sig) { // ±1σ bar
        ctx.strokeStyle = c.amber; ctx.lineWidth = 3; ctx.globalAlpha = 0.7;
        ctx.beginPath(); ctx.moveTo(v.X(px - S.sig[i]), v.Y(py) + 15); ctx.lineTo(v.X(px + S.sig[i]), v.Y(py) + 15); ctx.stroke(); ctx.globalAlpha = 1;
      }
      ctx.beginPath(); ctx.arc(v.X(px), v.Y(py), 12, 0, 2 * Math.PI);
      ctx.fillStyle = c.card; ctx.fill(); ctx.strokeStyle = S.reach.has(i) ? c.fg : c.red; ctx.lineWidth = 1.6; ctx.stroke();
      ctx.fillStyle = c.fg; ctx.fillText(nm, v.X(px) - 7, v.Y(py) + 4);
    });
    // ---- bottom: Λ sparsity and Cholesky factor in the chosen order ----
    const cell = Math.max(10, Math.min(22, (W - 80) / 2 / 8));
    const y0 = topH + 28, x1 = 24, x2 = Math.max(W / 2 + 10, x1 + cell * 8 + 30);
    const mat = (ox, M, title, fill) => {
      ctx.fillStyle = c.muted; ctx.fillText(title, ox, y0 - 8);
      S.ord.forEach((vi, r) => {
        ctx.fillStyle = c.faint; ctx.fillText(NAMES[vi], ox - 20 + (r < 0 ? 0 : 0), y0 + r * cell + cell * 0.7);
        ctx.fillText(NAMES[vi], ox + r * cell + 1, y0 + 7 * cell + 12);
        for (let col = 0; col < 7; col++) {
          const val = M[r][col], nz = Math.abs(val) > 1e-9;
          const isFill = fill && nz && Math.abs(S.P[r][col]) < 1e-12;
          ctx.fillStyle = !nz ? c.grid : isFill ? c.red : r === col ? c.acc : c.line;
          ctx.globalAlpha = nz ? 0.85 : 1;
          ctx.fillRect(ox + col * cell + 1, y0 + r * cell + 1, cell - 2, cell - 2);
          ctx.globalAlpha = 1;
        }
      });
    };
    const nnz = (M, lower) => M.reduce((a, row, i) => a + row.filter((x, j) => (!lower || j <= i) && Math.abs(x) > 1e-9).length, 0);
    mat(x1 + 20, S.P, "Information matrix Λ = AᵀΣ⁻¹A (reordered)", false);
    mat(x2 + 20, S.R, "Cholesky factor (red = fill-in)", true);
    const fill = S.R.reduce((a, row, i) => a + row.filter((x, j) => j <= i && Math.abs(x) > 1e-9 && Math.abs(S.P[i][j]) < 1e-12).length, 0);
    let msg;
    if (!S.rankOK) msg = `<b style="color:${c.red}">No unique answer.</b> Some variables (red rings) are not tied to anything absolute, so the whole group can slide without changing any factor's error (gauge freedom). Turn the prior back on or add factors.`;
    else {
      const err = S.x.reduce((a, xv, i) => a + (xv - TRUE[i]) ** 2, 0);
      msg = `${fs.length} factors · Λ has ${nnz(S.P, true)} non-zeros in its lower triangle, the factor has ${nnz(S.R, true)} (fill-in ${fill}) · ` +
        `x4 = ${S.x[4].toFixed(3)} ± ${S.sig[4].toFixed(3)} m · RMS error vs truth ${Math.sqrt(err / 7).toFixed(3)} m`;
    }
    w.say(`<span style="color:${c.fg}">■</span> prior &nbsp;<span style="color:${c.line}">■</span> odometry &nbsp;<span style="color:${c.acc}">■</span> landmark &nbsp;<span style="color:${c.red}">■</span> loop closure &nbsp;<span style="color:${c.amber}">━</span> ±1σ<br>${msg}`);
  }
});

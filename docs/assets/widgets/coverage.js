/* Coverage path planning (after PythonRobotics PathPlanning/GridBasedSweepCPP, WavefrontCPP, SpiralSpanningTreeCPP).
 * Goal: visit every free cell, like a lawn mower or floor cleaner, with as few repeats as possible.
 *   Sweep: back-and-forth columns (boustrophedon).  Wavefront: distance-from-goal map, always step to the
 *   unvisited neighbour that is farthest from the goal.  Spanning tree: build a tree on 2×2 blocks and walk
 *   around it, which visits every cell exactly once.
 */
KB.register("coverage", (el) => {
  const NX = 24, NY = 16;
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "algo", label: "Method", options: ["Boustrophedon sweep", "Wavefront", "Spiral spanning tree"], value: "Boustrophedon sweep" },
      { k: "map", label: "Room", options: ["two pillars", "L-shaped room", "empty"], value: "two pillars" },
      { k: "go", button: "Play" },
    ],
    onChange: () => { plan(); play(); }, onButton: () => play(),
  }, null);
  let occ, path, shown = 0, anim;
  const id = (i, j) => j * NX + i, freeC = (i, j) => i >= 0 && j >= 0 && i < NX && j < NY && !occ[id(i, j)];
  function room() {
    occ = new Uint8Array(NX * NY);
    const block = (i0, j0, i1, j1) => { for (let j = j0; j < j1; j++) for (let i = i0; i < i1; i++) occ[id(i, j)] = 1; };
    if (w.p.map === "two pillars") { block(6, 4, 10, 8); block(14, 8, 18, 14); }
    if (w.p.map === "L-shaped room") block(12, 8, 24, 16);
  }
  function bfsTo(from, visited) {   // shortest 4-connected path to the nearest unvisited free cell
    const par = new Int32Array(NX * NY).fill(-2), q = [from]; par[from] = -1;
    while (q.length) { const c = q.shift(), i = c % NX, j = (c / NX) | 0;
      if (!visited[c]) { const p = []; let x = c; while (x !== from) { p.unshift(x); x = par[x]; } return p; }
      for (const [a, b] of [[i + 1, j], [i - 1, j], [i, j + 1], [i, j - 1]]) if (freeC(a, b) && par[id(a, b)] === -2) { par[id(a, b)] = c; q.push(id(a, b)); } }
    return null;
  }
  function plan() {
    room();
    const total = occ.reduce((a, o) => a + (o ? 0 : 1), 0), visited = new Uint8Array(NX * NY);
    path = [];
    if (w.p.algo === "Spiral spanning tree") {
      const CX = NX / 2, CY = NY / 2, cfree = (I, J) => I >= 0 && J >= 0 && I < CX && J < CY && [0, 1].every((a) => [0, 1].every((b) => freeC(2 * I + a, 2 * J + b)));
      const E = new Set(), seen = new Uint8Array(CX * CY), key = (a, b) => (a < b ? a + "," + b : b + "," + a);
      const dfs = (I, J) => { seen[J * CX + I] = 1; for (const [dI, dJ] of [[1, 0], [0, 1], [-1, 0], [0, -1]]) { const A = I + dI, B = J + dJ; if (cfree(A, B) && !seen[B * CX + A]) { E.add(key(J * CX + I, B * CX + A)); dfs(A, B); } } };
      dfs(0, 0);
      const coarse = (i, j) => [i >> 1, j >> 1], cid = (I, J) => J * CX + I;
      const linked = (i1, j1, i2, j2) => {
        const [I1, J1] = coarse(i1, j1), [I2, J2] = coarse(i2, j2);
        if (I1 !== I2 || J1 !== J2) return E.has(key(cid(I1, J1), cid(I2, J2)));
        // same block: a tree edge leaving the block between these two sub-cells blocks the move
        const a = i1 & 1, b = j1 & 1, c = i2 & 1, d = j2 & 1;
        if (b === d) { const dir = b ? [0, 1] : [0, -1]; return !E.has(key(cid(I1, J1), cid(I1 + dir[0], J1 + dir[1]))); }
        const dir = a ? [1, 0] : [-1, 0]; return !E.has(key(cid(I1, J1), cid(I1 + dir[0], J1 + dir[1])));
      };
      let cur = id(0, 0), prev = -1;
      for (let k = 0; k < NX * NY; k++) {
        path.push(cur); visited[cur] = 1; const i = cur % NX, j = (cur / NX) | 0;
        const nx = [[i + 1, j], [i, j + 1], [i - 1, j], [i, j - 1]].filter(([a, b]) => a >= 0 && b >= 0 && a < NX && b < NY && cfree(a >> 1, b >> 1) && linked(i, j, a, b)).map(([a, b]) => id(a, b)).filter((n) => n !== prev);
        if (!nx.length || nx[0] === path[0]) break;
        prev = cur; cur = nx[0];
      }
    } else {
      let dist = null;
      if (w.p.algo === "Wavefront") {   // distance transform from the goal corner
        dist = new Float64Array(NX * NY).fill(-1); const g = id(NX - 1, NY - 1 - (w.p.map === "L-shaped room" ? 8 : 0)); dist[g] = 0; const q = [g];
        while (q.length) { const c = q.shift(), i = c % NX, j = (c / NX) | 0; for (const [a, b] of [[i + 1, j], [i - 1, j], [i, j + 1], [i, j - 1]]) if (freeC(a, b) && dist[id(a, b)] < 0) { dist[id(a, b)] = dist[c] + 1; q.push(id(a, b)); } }
      }
      let cur = id(0, 0), dir = 1; path.push(cur); visited[cur] = 1;
      for (let guard = 0; guard < NX * NY * 4; guard++) {
        const i = cur % NX, j = (cur / NX) | 0;
        let next = -1;
        if (dist) { let best = -1; for (const [a, b] of [[i, j + 1], [i, j - 1], [i + 1, j], [i - 1, j]]) if (freeC(a, b) && !visited[id(a, b)] && dist[id(a, b)] > best) { best = dist[id(a, b)]; next = id(a, b); } }
        else if (freeC(i, j + dir) && !visited[id(i, j + dir)]) next = id(i, j + dir);
        else if (freeC(i + 1, j) && !visited[id(i + 1, j)]) { next = id(i + 1, j); dir = -dir; }
        if (next >= 0) { path.push(next); visited[next] = 1; cur = next; continue; }
        const hop = bfsTo(cur, visited); if (!hop) break;
        hop.forEach((c) => path.push(c)); cur = hop[hop.length - 1]; visited[cur] = 1;
        if (!dist) dir = freeC(cur % NX, ((cur / NX) | 0) + 1) && !visited[id(cur % NX, ((cur / NX) | 0) + 1)] ? 1 : -1;
      }
    }
    path.total = total;
  }
  function play() { if (anim) anim.stop(); shown = 0; anim = KB.loop(w, () => { shown += 2; draw(); return shown < path.length; }); }
  function draw() {
    const g = w.frame(), { ctx, c } = g;
    const v = KB.view({ x: 4, y: 4, w: g.W - 8, h: g.H - 8 }, [0, NX], [0, NY], true), cs = v.s;
    const n = Math.min(shown, path.length), vis = new Uint8Array(NX * NY), cnt = new Uint8Array(NX * NY);
    for (let k = 0; k < n; k++) { vis[path[k]] = 1; cnt[path[k]]++; }
    for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) {
      const k = id(i, j); ctx.fillStyle = occ[k] ? c.fg : cnt[k] > 1 ? "rgba(245,158,11,.45)" : vis[k] ? "rgba(34,197,94,.30)" : c.grid;
      ctx.fillRect(v.X(i) + 0.5, v.Y(j + 1) + 0.5, cs - 1, cs - 1);
    }
    KB.path(ctx, v, path.slice(0, n).map((k) => [(k % NX) + 0.5, ((k / NX) | 0) + 0.5]), c.line, 2);
    if (n) { const k = path[n - 1]; KB.dot(ctx, v, (k % NX) + 0.5, ((k / NX) | 0) + 0.5, cs * 0.35, c.acc); }
    let covered = 0, repeats = 0; for (let k = 0; k < NX * NY; k++) { if (vis[k]) covered++; if (cnt[k] > 1) repeats += cnt[k] - 1; }
    w.say(`<span style="color:${c.green}">■</span> covered once &nbsp; <span style="color:${c.amber}">■</span> visited again · coverage ${((100 * covered) / path.total).toFixed(0)} % · ` +
      `${n} moves for ${path.total} free cells · ${repeats} repeat visits`);
  }
  plan(); play();
});

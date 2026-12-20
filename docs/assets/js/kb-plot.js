/* Shared helpers for lesson widgets (plots, controls, animation, maths).
 * Loaded after widgets.js. Every helper is optional: a widget can still draw by hand.
 *
 *   const w = KB.ui(el, { height: 300, controls: [
 *     { k: "q", label: "Process noise q", min: 0, max: 1, step: 0.01, value: 0.1 },
 *     { k: "algo", label: "Algorithm", options: ["A*", "Dijkstra"], value: "A*" },
 *     { k: "run", button: "Run again" },
 *   ]}, draw);
 *   function draw() { const g = w.frame(); ... }
 *
 * w.p holds the current values, w.frame() resizes and clears the canvas and returns
 * { ctx, W, H, c } where c is the theme palette, w.say(text) writes the readout.
 */
(function () {
  const KBX = window.KB;

  KBX.colors = function () {
    const v = (n, d) => KBX.css(n) || d;
    return {
      fg: v("--md-default-fg-color", "#0f172a"),
      muted: v("--md-default-fg-color--light", "#475569"),
      faint: v("--md-default-fg-color--lighter", "#94a3b8"),
      grid: v("--md-default-fg-color--lightest", "rgba(15,23,42,.08)"),
      line: v("--kb-cyan", "#0891b2"),
      acc: v("--kb-violet", "#7c3aed"),
      card: v("--kb-card", "#ffffff"),
      red: "#ef4444", green: "#22c55e", amber: "#f59e0b", pink: "#ec4899",
    };
  };

  KBX.ui = function (el, spec, draw) {
    const H = spec.height || 300;
    const p = {};
    const ctl = (spec.controls || []).map((c) => {
      if (c.button) return `<button type="button" class="md-button kb-btn" data-b="${c.k}">${c.button}</button>`;
      if (c.options) {
        p[c.k] = c.value ?? c.options[0];
        const opts = c.options.map((o) => `<option${o === p[c.k] ? " selected" : ""}>${o}</option>`).join("");
        return `<label>${c.label}<select data-k="${c.k}">${opts}</select></label>`;
      }
      if (c.check) {
        p[c.k] = !!c.value;
        return `<label class="kb-check"><input type="checkbox" data-k="${c.k}"${p[c.k] ? " checked" : ""}> ${c.label}</label>`;
      }
      p[c.k] = +c.value;
      return `<label>${c.label}: <b data-v="${c.k}">${fmt(p[c.k], c.step)}</b>
        <input type="range" data-k="${c.k}" min="${c.min}" max="${c.max}" step="${c.step}" value="${c.value}"></label>`;
    }).join("");
    const steps = {};
    (spec.controls || []).forEach((c) => { steps[c.k] = c.step; });
    el.innerHTML = `${spec.caption ? `<div class="kb-caption">${spec.caption}</div>` : ""}
      <canvas height="${H}"></canvas>
      ${ctl ? `<div class="kb-controls">${ctl}</div>` : ""}
      <div class="kb-readout"></div>`;
    const canvas = el.querySelector("canvas"), ctx = canvas.getContext("2d");
    const readout = el.querySelector(".kb-readout");
    const w = {
      el, canvas, ctx, p, H, buttons: {},
      frame() {
        const dpr = window.devicePixelRatio || 1;
        const W = canvas.clientWidth || 600;
        if (canvas.width !== Math.round(W * dpr) || canvas.height !== Math.round(H * dpr)) {
          canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
        }
        ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
        ctx.clearRect(0, 0, W, H);
        ctx.font = "11px Inter, sans-serif";
        return { ctx, W, H, c: KBX.colors() };
      },
      say(t) { readout.innerHTML = t; },
      set(k, v) {
        p[k] = v;
        const inp = el.querySelector(`[data-k="${k}"]`);
        if (inp) { if (inp.type === "checkbox") inp.checked = !!v; else inp.value = v; }
        const b = el.querySelector(`[data-v="${k}"]`); if (b) b.textContent = fmt(v, steps[k]);
      },
      alive() { return el.isConnected; },
    };
    el.querySelectorAll("[data-k]").forEach((inp) => {
      const ev = inp.tagName === "SELECT" || inp.type === "checkbox" ? "change" : "input";
      inp.addEventListener(ev, () => {
        const k = inp.dataset.k;
        p[k] = inp.type === "checkbox" ? inp.checked : inp.tagName === "SELECT" ? inp.value : +inp.value;
        const b = el.querySelector(`[data-v="${k}"]`); if (b) b.textContent = fmt(p[k], steps[k]);
        if (spec.onChange) spec.onChange(k, p[k]); else draw && draw();
      });
    });
    el.querySelectorAll("[data-b]").forEach((b) => {
      b.addEventListener("click", () => (spec.onButton ? spec.onButton(b.dataset.b, b) : draw && draw()));
      w.buttons[b.dataset.b] = b;
    });
    if (draw) {
      requestAnimationFrame(() => draw());
      let lastW = 0;
      new ResizeObserver(() => { if (canvas.clientWidth !== lastW) { lastW = canvas.clientWidth; draw(); } }).observe(canvas);
    }
    return w;
  };

  function fmt(v, step) {
    if (typeof v !== "number") return v;
    const d = step ? Math.max(0, -Math.floor(Math.log10(step) + 1e-9)) : 2;
    return v.toFixed(Math.min(d, 4));
  }
  KBX.fmt = fmt;

  /* Linear map from a world rectangle to a pixel box. Keeps aspect ratio when equal=true. */
  KBX.view = function (box, xr, yr, equal) {
    let [x0, x1] = xr, [y0, y1] = yr;
    let bw = box.w, bh = box.h, ox = box.x, oy = box.y;
    if (equal) {
      const s = Math.min(bw / (x1 - x0), bh / (y1 - y0));
      const nw = s * (x1 - x0), nh = s * (y1 - y0);
      ox += (bw - nw) / 2; oy += (bh - nh) / 2; bw = nw; bh = nh;
    }
    const v = {
      X: (x) => ox + ((x - x0) / (x1 - x0)) * bw,
      Y: (y) => oy + (1 - (y - y0) / (y1 - y0)) * bh,
      ix: (px) => x0 + ((px - ox) / bw) * (x1 - x0),
      iy: (py) => y0 + (1 - (py - oy) / bh) * (y1 - y0),
      s: bw / (x1 - x0), box: { x: ox, y: oy, w: bw, h: bh }, xr, yr,
    };
    return v;
  };

  /* Axes with grid lines and labels. Returns a view. */
  KBX.axes = function (g, xr, yr, o = {}) {
    const { ctx, W, H, c } = g;
    const L = o.left ?? 44, R = o.right ?? 12, T = o.top ?? 12, B = o.bottom ?? 28;
    const v = KBX.view({ x: L, y: T, w: (o.width ?? W) - L - R, h: H - T - B }, xr, yr, o.equal);
    const tick = (a, b, n) => { const raw = (b - a) / n, mag = Math.pow(10, Math.floor(Math.log10(raw)));
      const st = [1, 2, 5, 10].map((m) => m * mag).find((s) => s >= raw); return st; };
    const xs = o.xstep || tick(xr[0], xr[1], 6), ys = o.ystep || tick(yr[0], yr[1], 5);
    ctx.lineWidth = 1; ctx.strokeStyle = c.grid; ctx.fillStyle = c.muted;
    for (let x = Math.ceil(xr[0] / xs) * xs; x <= xr[1] + 1e-9; x += xs) {
      ctx.beginPath(); ctx.moveTo(v.X(x), v.Y(yr[0])); ctx.lineTo(v.X(x), v.Y(yr[1])); ctx.stroke();
      if (!o.nolabels) ctx.fillText(+x.toFixed(6) + "", v.X(x) - 6, v.Y(yr[0]) + 14);
    }
    for (let y = Math.ceil(yr[0] / ys) * ys; y <= yr[1] + 1e-9; y += ys) {
      ctx.beginPath(); ctx.moveTo(v.X(xr[0]), v.Y(y)); ctx.lineTo(v.X(xr[1]), v.Y(y)); ctx.stroke();
      if (!o.nolabels) { const t = +y.toFixed(6) + ""; ctx.fillText(t, v.X(xr[0]) - 6 - ctx.measureText(t).width, v.Y(y) + 4); }
    }
    if (o.xlabel) { ctx.fillText(o.xlabel, v.X(xr[1]) - ctx.measureText(o.xlabel).width, v.Y(yr[0]) - 4); }
    if (o.ylabel) { ctx.fillText(o.ylabel, v.X(xr[0]) + 4, v.Y(yr[1]) + 11); }
    return v;
  };

  /* Draw a polyline of [x, y] world points. */
  KBX.path = function (ctx, v, pts, color, width = 2, dash) {
    if (!pts.length) return;
    ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash || []);
    ctx.beginPath();
    pts.forEach((q, i) => (i ? ctx.lineTo(v.X(q[0]), v.Y(q[1])) : ctx.moveTo(v.X(q[0]), v.Y(q[1]))));
    ctx.stroke(); ctx.setLineDash([]);
  };
  KBX.dot = function (ctx, v, x, y, r, color, stroke) {
    ctx.beginPath(); ctx.arc(v.X(x), v.Y(y), r, 0, 2 * Math.PI);
    if (stroke) { ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.stroke(); } else { ctx.fillStyle = color; ctx.fill(); }
  };
  KBX.label = function (ctx, v, x, y, text, color, dx = 6, dy = -6) {
    ctx.fillStyle = color; ctx.fillText(text, v.X(x) + dx, v.Y(y) + dy);
  };
  /* A robot pose as a triangle pointing along theta. size in pixels. */
  KBX.pose = function (ctx, v, x, y, th, color, size = 9, fill = true) {
    const px = v.X(x), py = v.Y(y);
    ctx.beginPath();
    ctx.moveTo(px + size * Math.cos(th), py - size * Math.sin(th));
    ctx.lineTo(px + size * 0.6 * Math.cos(th + 2.4), py - size * 0.6 * Math.sin(th + 2.4));
    ctx.lineTo(px + size * 0.6 * Math.cos(th - 2.4), py - size * 0.6 * Math.sin(th - 2.4));
    ctx.closePath();
    if (fill) { ctx.fillStyle = color; ctx.fill(); } else { ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.stroke(); }
  };
  /* Covariance ellipse (k-sigma) of a 2x2 covariance [[a,b],[b,d]]. */
  KBX.ellipse = function (ctx, v, x, y, P, color, k = 2, fillAlpha = 0) {
    const a = P[0][0], b = P[0][1], d = P[1][1];
    const tr = (a + d) / 2, det = Math.sqrt(Math.max(0, ((a - d) / 2) ** 2 + b * b));
    const l1 = tr + det, l2 = Math.max(0, tr - det);
    const ang = Math.atan2(l1 - a, b || 1e-12);
    ctx.save(); ctx.translate(v.X(x), v.Y(y)); ctx.rotate(-(b === 0 ? (a >= d ? 0 : Math.PI / 2) : ang));
    ctx.beginPath(); ctx.ellipse(0, 0, Math.max(0.5, k * Math.sqrt(l1) * v.s), Math.max(0.5, k * Math.sqrt(l2) * v.s), 0, 0, 2 * Math.PI);
    if (fillAlpha) { ctx.globalAlpha = fillAlpha; ctx.fillStyle = color; ctx.fill(); ctx.globalAlpha = 1; }
    ctx.strokeStyle = color; ctx.lineWidth = 1.5; ctx.stroke(); ctx.restore();
  };

  /* Seeded random numbers so a demo looks the same every time it loads. */
  KBX.rng = function (seed = 1) {
    let s = seed >>> 0 || 1;
    const r = () => { s ^= s << 13; s >>>= 0; s ^= s >>> 17; s ^= s << 5; s >>>= 0; return s / 4294967296; };
    r.normal = () => { let u = 0, w = 0; while (u === 0) u = r(); w = r(); return Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * w); };
    return r;
  };

  /* requestAnimationFrame loop that stops when the widget leaves the page. step(dt) returns false to stop. */
  KBX.loop = function (w, step) {
    let last = null, running = true, id = null;
    const tick = (t) => {
      if (!running || !w.alive()) return;
      const dt = last === null ? 0 : Math.min(0.05, (t - last) / 1000); last = t;
      if (step(dt) === false) { running = false; return; }
      id = requestAnimationFrame(tick);
    };
    id = requestAnimationFrame(tick);
    return { stop() { running = false; cancelAnimationFrame(id); }, get running() { return running; } };
  };

  /* Pointer position in world coordinates; handler(kind, x, y, ev) with kind down|move|up. */
  KBX.pointer = function (canvas, getView, handler) {
    let down = false;
    const pos = (e) => { const r = canvas.getBoundingClientRect(); const v = getView(); return [v.ix(e.clientX - r.left), v.iy(e.clientY - r.top)]; };
    canvas.style.touchAction = "none";
    canvas.addEventListener("pointerdown", (e) => { down = true; canvas.setPointerCapture(e.pointerId); handler("down", ...pos(e), e); });
    canvas.addEventListener("pointermove", (e) => handler(down ? "drag" : "move", ...pos(e), e));
    canvas.addEventListener("pointerup", (e) => { down = false; handler("up", ...pos(e), e); });
  };

  /* Small dense linear algebra, enough for 2-6 state filters. */
  const M = {
    zeros: (r, c) => Array.from({ length: r }, () => new Array(c).fill(0)),
    eye: (n, s = 1) => Array.from({ length: n }, (_, i) => Array.from({ length: n }, (_, j) => (i === j ? s : 0))),
    T: (A) => A[0].map((_, j) => A.map((r) => r[j])),
    mul: (A, B) => A.map((r) => B[0].map((_, j) => r.reduce((s, a, k) => s + a * B[k][j], 0))),
    add: (A, B) => A.map((r, i) => r.map((a, j) => a + B[i][j])),
    sub: (A, B) => A.map((r, i) => r.map((a, j) => a - B[i][j])),
    scale: (A, s) => A.map((r) => r.map((a) => a * s)),
    col: (v) => v.map((x) => [x]),
    flat: (A) => A.map((r) => r[0]),
    inv(A) {
      const n = A.length, a = A.map((r, i) => [...r, ...M.eye(n)[i]]);
      for (let i = 0; i < n; i++) {
        let p = i; for (let r = i + 1; r < n; r++) if (Math.abs(a[r][i]) > Math.abs(a[p][i])) p = r;
        [a[i], a[p]] = [a[p], a[i]];
        const d = a[i][i] || 1e-12; for (let j = 0; j < 2 * n; j++) a[i][j] /= d;
        for (let r = 0; r < n; r++) if (r !== i) { const f = a[r][i]; for (let j = 0; j < 2 * n; j++) a[r][j] -= f * a[i][j]; }
      }
      return a.map((r) => r.slice(n));
    },
    chol(A) {
      const n = A.length, L = M.zeros(n, n);
      for (let i = 0; i < n; i++) for (let j = 0; j <= i; j++) {
        let s = A[i][j]; for (let k = 0; k < j; k++) s -= L[i][k] * L[j][k];
        L[i][j] = i === j ? Math.sqrt(Math.max(s, 1e-12)) : s / L[j][j];
      }
      return L;
    },
  };
  KBX.M = M;
  KBX.wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));

  /* Binary heap keyed by f, for graph search widgets. */
  KBX.Heap = class {
    constructor() { this.a = []; }
    get size() { return this.a.length; }
    push(item, key) {
      const a = this.a; a.push([key, item]); let i = a.length - 1;
      while (i > 0) { const p = (i - 1) >> 1; if (a[p][0] <= a[i][0]) break; [a[p], a[i]] = [a[i], a[p]]; i = p; }
    }
    pop() {
      const a = this.a, top = a[0], last = a.pop();
      if (a.length) { a[0] = last; let i = 0;
        for (;;) { const l = 2 * i + 1, r = l + 1; let m = i;
          if (l < a.length && a[l][0] < a[m][0]) m = l; if (r < a.length && a[r][0] < a[m][0]) m = r;
          if (m === i) break; [a[m], a[i]] = [a[i], a[m]]; i = m; } }
      return top && top[1];
    }
    peekKey() { return this.a.length ? this.a[0][0] : Infinity; }
  };
})();

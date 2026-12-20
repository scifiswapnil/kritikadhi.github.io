/* Struct layout: the same fields in different orders, with alignment padding drawn byte by byte.
 * Usage: <div class="kb-widget" data-widget="cpp-struct-layout"></div>
 */
KB.register("cpp-struct-layout", (el) => {
  const F = {
    id: { t: "uint8_t id", s: 1 }, stamp: { t: "double stamp_s", s: 8 }, seq: { t: "uint16_t seq", s: 2 },
    gyro: { t: "float gyro_z", s: 4 }, mode: { t: "Mode mode", s: 1 }, accel: { t: "double accel_x", s: 8 },
  };
  const ORDERS = {
    "As first written": ["id", "stamp", "seq", "gyro", "mode", "accel"],
    "Smallest first": ["id", "mode", "seq", "gyro", "stamp", "accel"],
    "Largest first": ["stamp", "accel", "gyro", "seq", "id", "mode"],
    "Worst case": ["id", "stamp", "mode", "accel", "seq", "gyro"],
  };
  const COLORS = ["#0891b2", "#7c3aed", "#f59e0b", "#22c55e", "#ec4899", "#3b82f6"];
  const w = KB.ui(el, {
    height: 300,
    controls: [
      { k: "order", label: "Field order", options: Object.keys(ORDERS), value: "As first written" },
      { k: "packed", label: "#pragma pack(1) (no padding)", check: true, value: false },
      { k: "endian", label: "Wire value 0x12345678 as", options: ["little-endian (x86, ARM)", "big-endian (network order)"] },
    ],
  }, draw);

  function layout() {
    let off = 0, maxA = 1; const cells = [], rows = [];
    ORDERS[w.p.order].forEach((k, i) => {
      const f = F[k], a = w.p.packed ? 1 : f.s; maxA = Math.max(maxA, a);
      while (off % a) cells.push({ pad: true }), off++;
      rows.push({ ...f, off, color: COLORS[Object.keys(F).indexOf(k)] });
      for (let b = 0; b < f.s; b++) cells.push({ color: COLORS[Object.keys(F).indexOf(k)], first: b === 0, name: k });
      off += f.s;
    });
    while (off % maxA) cells.push({ pad: true, tail: true }), off++;
    return { cells, rows, size: off, align: maxA };
  }

  function draw() {
    const g = w.frame(), { ctx, W, c } = g, L = layout();
    const cs = Math.min(26, (W * 0.5 - 20) / 8), x0 = 14, y0 = 22;
    ctx.fillStyle = c.muted; ctx.fillText("offset", x0, 14);
    for (let i = 0; i < 8; i++) ctx.fillText(i, x0 + 40 + i * cs + cs / 2 - 3, 14);
    L.cells.forEach((cell, i) => {
      const r = Math.floor(i / 8), col = i % 8, x = x0 + 40 + col * cs, y = y0 + r * cs;
      if (col === 0) { ctx.fillStyle = c.muted; ctx.fillText(String(r * 8).padStart(2, " "), x0 + 8, y + cs / 2 + 4); }
      if (cell.pad) {
        ctx.strokeStyle = c.red; ctx.lineWidth = 1; ctx.strokeRect(x + 1, y + 1, cs - 2, cs - 2);
        ctx.save(); ctx.beginPath(); ctx.rect(x + 1, y + 1, cs - 2, cs - 2); ctx.clip();
        for (let d = -cs; d < cs; d += 5) { ctx.beginPath(); ctx.moveTo(x + d, y + cs); ctx.lineTo(x + d + cs, y); ctx.stroke(); }
        ctx.restore();
      } else {
        ctx.fillStyle = cell.color; ctx.globalAlpha = cell.first ? 1 : 0.65; ctx.fillRect(x + 1, y + 1, cs - 2, cs - 2); ctx.globalAlpha = 1;
      }
    });
    // legend / offsets table
    const tx = x0 + 60 + 8 * cs;
    ctx.font = "11px 'JetBrains Mono', monospace";
    ctx.fillStyle = c.muted; ctx.fillText("struct ImuPacket {", tx, 30);
    L.rows.forEach((r, i) => {
      ctx.fillStyle = r.color; ctx.fillRect(tx + 8, 38 + i * 18, 10, 10);
      ctx.fillStyle = c.fg; ctx.fillText(`${r.t};`.padEnd(18) + `// @${r.off}`, tx + 24, 47 + i * 18);
    });
    ctx.fillStyle = c.muted; ctx.fillText("};", tx, 47 + L.rows.length * 18);
    const pad = L.cells.filter((x) => x.pad).length, data = L.size - pad;
    ctx.fillStyle = c.fg; ctx.fillText(`sizeof = ${L.size}   alignof = ${L.align}`, tx, 70 + L.rows.length * 18);
    // endianness
    const ey = 250, bytesLE = ["78", "56", "34", "12"], be = w.p.endian.startsWith("big");
    const bs = be ? [...bytesLE].reverse() : bytesLE;
    ctx.font = "11px Inter, sans-serif"; ctx.fillStyle = c.muted;
    ctx.fillText("uint32_t 0x12345678 in memory, lowest address first:", x0, ey - 8);
    bs.forEach((b, i) => {
      const x = x0 + i * 48; ctx.strokeStyle = c.line; ctx.lineWidth = 1.5; ctx.strokeRect(x, ey, 44, 26);
      ctx.fillStyle = c.fg; ctx.font = "12px 'JetBrains Mono', monospace"; ctx.fillText("0x" + b, x + 6, ey + 17);
      ctx.font = "10px Inter, sans-serif"; ctx.fillStyle = c.faint; ctx.fillText("+" + i, x + 18, ey + 40);
    });
    w.say(`${data} bytes of data, <b style="color:${c.red}">${pad} bytes of padding</b> (${Math.round(100 * pad / L.size)} %). ` +
      `1000 samples = ${L.size * 1000} bytes. ${w.p.packed ? "Packed: smallest, but members may sit at unaligned addresses (slow or a fault on some CPUs)." : "Each member starts at a multiple of its own size; the total is rounded up to the largest alignment."}`);
  }
});

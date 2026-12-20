/* What one byte looks like on the wire for UART, SPI and I²C.
 *   UART: idle high, start bit 0, 8 data bits LSB first, optional parity, stop bit 1.  No clock line.
 *   SPI:  chip select low, clock SCK, data on MOSI (MSB first), sampled on the rising edge (mode 0).
 *   I²C:  START (SDA falls while SCL high), 7-bit address + R/W, ACK from the device, data byte, ACK, STOP.
 */
KB.register("bus-waveforms", (el) => {
  const w = KB.ui(el, {
    height: 300,
    caption: "Pick a bus and a byte. Shaded columns are the moments the receiver samples the data line.",
    controls: [
      { k: "bus", label: "Bus", options: ["UART", "SPI", "I²C"], value: "UART" },
      { k: "byte", label: "data byte", min: 0, max: 255, step: 1, value: 0x4B },
      { k: "addr", label: "I²C device address", min: 8, max: 119, step: 1, value: 0x68 },
      { k: "parity", check: true, label: "UART even parity", value: false },
    ],
  }, draw);
  const hex = (n, d = 2) => "0x" + n.toString(16).toUpperCase().padStart(d, "0");
  function draw() {
    const g = w.frame(), { ctx, W, H, c } = g;
    const b = w.p.byte | 0, bus = w.p.bus;
    let lines = [], marks = [], labels = [], n = 0;
    if (bus === "UART") {
      const bitsLSB = [...Array(8)].map((_, i) => (b >> i) & 1), par = bitsLSB.reduce((s, x) => s + x, 0) % 2;
      const seq = [1, 1, 0, ...bitsLSB, ...(w.p.parity ? [par] : []), 1, 1];
      n = seq.length; lines = [{ name: "TX", v: seq }];
      seq.forEach((_, i) => { if (i >= 3 && i < 11) marks.push(i + 0.5); });
      labels = seq.map((x, i) => i === 2 ? "start" : i >= 3 && i < 11 ? `b${i - 3}` : (w.p.parity && i === 11) ? "par" : (i === seq.length - 2 ? "stop" : ""));
    } else if (bus === "SPI") {
      const bits = [...Array(8)].map((_, i) => (b >> (7 - i)) & 1);
      n = 20; const cs = [], sck = [], mosi = [];
      for (let i = 0; i < 20; i++) { const k = Math.floor((i - 2) / 2); const inByte = i >= 2 && i < 18; cs.push(i >= 1 && i < 19 ? 0 : 1); sck.push(inByte && (i - 2) % 2 === 1 ? 1 : 0); mosi.push(inByte ? bits[k] : 1); if (inByte && (i - 2) % 2 === 1) marks.push(i + 0.02); }
      lines = [{ name: "CS", v: cs }, { name: "SCK", v: sck }, { name: "MOSI", v: mosi }];
      labels = [...Array(20)].map((_, i) => (i >= 2 && i < 18 && (i - 2) % 2 === 0) ? `b${7 - Math.floor((i - 2) / 2)}` : "");
    } else {
      // half-bit resolution: each bit uses 2 slots (SCL low, SCL high)
      const addrBits = [...Array(7)].map((_, i) => (w.p.addr >> (6 - i)) & 1), dataBits = [...Array(8)].map((_, i) => (b >> (7 - i)) & 1);
      const frame = [...addrBits, 0 /* write */, 0 /* ACK */, ...dataBits, 0 /* ACK */];
      const names = [...addrBits.map((_, i) => `A${6 - i}`), "W", "ACK", ...dataBits.map((_, i) => `D${7 - i}`), "ACK"];
      const scl = [1, 1], sda = [1, 0]; labels = ["", "START"];
      frame.forEach((x, i) => { scl.push(0, 1); sda.push(x, x); labels.push(names[i], ""); marks.push(scl.length - 1 + 0.5); });
      scl.push(0, 1, 1); sda.push(0, 0, 1); labels.push("", "STOP", "");
      n = scl.length; lines = [{ name: "SCL", v: scl }, { name: "SDA", v: sda }];
    }
    const L = 48, R = 10, rowH = Math.min(70, (H - 30) / lines.length), bw = (W - L - R) / n;
    ctx.globalAlpha = 0.12; ctx.fillStyle = c.acc; marks.forEach((m) => ctx.fillRect(L + (m - 0.5) * bw, 6, bw, H - 30)); ctx.globalAlpha = 1;
    lines.forEach((ln, r) => {
      const y0 = 14 + r * rowH, hi = y0 + 6, lo = y0 + rowH - 22;
      ctx.fillStyle = c.muted; ctx.fillText(ln.name, 6, (hi + lo) / 2 + 4);
      ctx.strokeStyle = r === lines.length - 1 ? c.line : c.fg; ctx.lineWidth = 2; ctx.beginPath();
      ln.v.forEach((x, i) => { const y = x ? hi : lo, xa = L + i * bw; if (!i) ctx.moveTo(xa, y); else ctx.lineTo(xa, y); ctx.lineTo(xa + bw, y); });
      ctx.stroke();
    });
    ctx.fillStyle = c.fg; labels.forEach((t, i) => { if (t) ctx.fillText(t, L + i * bw + 2, H - 10); });
    const bin = b.toString(2).padStart(8, "0");
    const txt = {
      "UART": `byte ${hex(b)} = ${bin}b, sent least significant bit first, framed by a start bit (0) and a stop bit (1). Both sides must agree on the baud rate: at 115200 baud each bit lasts 8.7 µs and this ${w.p.parity ? 11 : 10}-bit frame takes ${(((w.p.parity ? 11 : 10) / 115200) * 1e6).toFixed(1)} µs.`,
      "SPI": `byte ${hex(b)} = ${bin}b, most significant bit first. The master drives the clock, so no baud rate has to match; full duplex (MISO returns a byte at the same time). Each device needs its own chip-select line.`,
      "I²C": `two wires shared by up to ~100 devices. Address ${hex(w.p.addr)} (an IMU such as the MPU-6050 uses 0x68), write bit, the device pulls SDA low to ACK, then data ${hex(b)}, ACK, STOP. Open-drain lines with pull-up resistors let any device pull low.`,
    }[bus];
    w.say(txt);
  }
});

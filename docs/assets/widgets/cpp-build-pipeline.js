/* C++ build pipeline: inject a bug and see which stage (preprocess, compile, link, run) stops the line.
 * Usage: <div class="kb-widget" data-widget="cpp-build-pipeline"></div>
 */
KB.register("cpp-build-pipeline", (el) => {
  const BUGS = {
    "No bug": null,
    "Missing semicolon": { stage: 2, lane: 1, msg: "main.cpp:5:58: error: expected ';' before '}' token",
      why: "The compiler reads one file at a time and can point at the exact line." },
    "Header not found": { stage: 1, lane: 1, msg: "main.cpp:2:10: fatal error: imu.hpp: No such file or directory",
      why: "The preprocessor could not paste the header. Fix the include path (target_include_directories)." },
    "Missing definition": { stage: 3, lane: -1, msg: "/usr/bin/ld: main.o: in function 'main': undefined reference to 'robot::read_pitch()'",
      why: "Every file compiled, but no object file defines the function. The linker names the caller, not the culprit." },
    "Body in header, included twice": { stage: 3, lane: -1, msg: "/usr/bin/ld: main.o: multiple definition of 'robot::gain()'; imu.o: first defined here",
      why: "One Definition Rule: the body was pasted into two .cpp files. Mark it inline or move it to imu.cpp." },
    "Uninitialised variable (-Werror)": { stage: 2, lane: 0, msg: "imu.cpp:4:12: error: 'x' is used uninitialized [-Werror=uninitialized]",
      why: "A warning promoted to an error. Without -Werror this would build and misbehave at run time." },
    "Out-of-bounds read": { stage: 4, lane: -1, msg: null,
      why: "Nothing at build time can see it. Only running (ideally under a sanitizer) reveals it." },
  };
  const STAGES = ["Source", "Preprocess", "Compile", "Link", "Run"];
  const w = KB.ui(el, {
    height: 250,
    controls: [
      { k: "bug", label: "Inject a bug", options: Object.keys(BUGS), value: "No bug" },
      { k: "asan", label: "Run with AddressSanitizer", check: true, value: false },
      { k: "go", button: "Build" },
    ],
    onChange: () => start(),
    onButton: () => start(),
  }, draw);
  let t = 0, anim = null;

  function start() {
    t = 0; if (anim) anim.stop();
    anim = KB.loop(w, (dt) => { t += dt * 1.6; draw(); return t < stopAt() + 0.6; });
  }
  function stopAt() { const b = BUGS[w.p.bug]; return b ? b.stage : 4.4; }

  function box(ctx, x, y, bw, bh, fill, stroke, text, tc) {
    ctx.fillStyle = fill; ctx.strokeStyle = stroke; ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.roundRect(x, y, bw, bh, 6); ctx.fill(); ctx.stroke();
    ctx.fillStyle = tc; ctx.textAlign = "center"; ctx.fillText(text, x + bw / 2, y + bh / 2 + 4); ctx.textAlign = "left";
  }

  function draw() {
    const g = w.frame(), { ctx, W, c } = g;
    const b = BUGS[w.p.bug], stop = stopAt(), colW = (W - 20) / 5;
    const lanes = [["imu.cpp", "imu.cpp + headers", "imu.o"], ["main.cpp", "main.cpp + headers", "main.o"]];
    const prog = Math.min(t, stop);
    ctx.font = "11px Inter, sans-serif";
    STAGES.forEach((s, i) => {
      const x = 10 + i * colW;
      ctx.fillStyle = c.muted; ctx.textAlign = "center"; ctx.fillText(s, x + colW / 2, 18); ctx.textAlign = "left";
    });
    const state = (stage, lane) => {
      if (prog < stage - 0.05) return "todo";
      if (b && stage === b.stage && (b.lane === -1 || b.lane === lane) && t >= b.stage) return "fail";
      if (b && stage > b.stage) return "todo";
      return "done";
    };
    const col = (st) => st === "fail" ? [c.red, "#fff"] : st === "done" ? [c.line, "#fff"] : [c.card, c.faint];
    for (let L = 0; L < 2; L++) {
      const y = 40 + L * 62;
      for (let s = 0; s < 3; s++) {
        const st = s === 0 ? "done" : state(s, L);
        const [f, tc] = col(st);
        box(ctx, 14 + s * colW, y, colW - 14, 40, st === "todo" ? c.card : f, st === "todo" ? c.grid : f, lanes[L][s], st === "todo" ? c.faint : tc);
        if (s < 2) arrow(ctx, 14 + s * colW + colW - 14, y + 20, 14 + (s + 1) * colW, y + 20, c.faint);
      }
      arrow(ctx, 14 + 3 * colW - 14, y + 20, 14 + 3 * colW, 101, c.faint);
    }
    const lst = state(3, -1), [lf, ltc] = col(lst);
    box(ctx, 14 + 3 * colW, 80, colW - 14, 42, lst === "todo" ? c.card : lf, lst === "todo" ? c.grid : lf, "robot_demo", lst === "todo" ? c.faint : ltc);
    arrow(ctx, 14 + 4 * colW - 14, 101, 14 + 4 * colW, 101, c.faint);
    let rst = state(4, -1);
    const runFail = b && b.stage === 4;
    if (runFail && rst === "fail" && !w.p.asan) rst = "warn";
    const rf = rst === "warn" ? c.amber : col(rst)[0];
    box(ctx, 14 + 4 * colW, 80, colW - 24, 42, rst === "todo" ? c.card : rf, rst === "todo" ? c.grid : rf, "./robot_demo", rst === "todo" ? c.faint : "#fff");
    // progress marker
    const px = 10 + Math.min(prog + 0.5, 5) * colW;
    ctx.strokeStyle = c.acc; ctx.setLineDash([4, 4]); ctx.beginPath(); ctx.moveTo(px, 28); ctx.lineTo(px, 160); ctx.stroke(); ctx.setLineDash([]);
    // message terminal
    const done = t >= stop;
    ctx.fillStyle = "rgba(15,23,42,.92)"; ctx.beginPath(); ctx.roundRect(10, 170, W - 20, 70, 6); ctx.fill();
    ctx.font = "11px 'JetBrains Mono', monospace";
    let lines = ["$ cmake --build build && ./build/robot_demo"];
    if (done) {
      if (!b) lines.push("[100%] Built target robot_demo", "yaw rate: 0.02 rad/s");
      else if (b.stage === 4) lines.push("[100%] Built target robot_demo", w.p.asan ? "==4242==ERROR: AddressSanitizer: heap-buffer-overflow READ of size 4 at main.cpp:9" : "yaw rate: 1.4013e-45 rad/s   (garbage, no error: undefined behaviour)");
      else lines.push(b.msg);
    }
    lines.forEach((s, i) => { ctx.fillStyle = i === 0 ? "#94a3b8" : (b && i === lines.length - 1 && (b.stage < 4 || w.p.asan) ? "#fca5a5" : "#a7f3d0"); ctx.fillText(s.slice(0, Math.floor((W - 40) / 6.6)), 20, 192 + i * 18); });
    w.say(done ? (b ? `<b>${b.stage === 4 ? "Run time" : STAGES[b.stage]}</b> stopped the line. ${b.why}` : "Every stage passed: headers pasted, both files compiled, the linker matched every call, the program ran.") : "building...");
  }
  function arrow(ctx, x0, y0, x1, y1, col) {
    ctx.strokeStyle = col; ctx.lineWidth = 1.2; ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1 - 2, y1); ctx.stroke();
    const a = Math.atan2(y1 - y0, x1 - x0);
    ctx.fillStyle = col; ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x1 - 6 * Math.cos(a - 0.4), y1 - 6 * Math.sin(a - 0.4)); ctx.lineTo(x1 - 6 * Math.cos(a + 0.4), y1 - 6 * Math.sin(a + 0.4)); ctx.fill();
  }
  setTimeout(start, 200);
});

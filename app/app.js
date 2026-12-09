// Phone app: talks to the robot's firmware over a WebSocket (same page origin, /ws), reads frames from the camera
// board (http://<host>:8081 by default, ?cam=URL to change), runs the weed detector in the browser and sends the
// stem boxes to the firmware, which maps the weeds and pulls them.
"use strict";
(() => {
  const $ = id => document.getElementById(id);
  const params = new URLSearchParams(location.search);
  const CAM = params.get("cam") || `${location.protocol}//${location.hostname}:8081`;
  const COLORS = ["#f0d43a", "#ff5a5f", "#38d0f0", "#d070ff"];     // rice, barnyard grass, broadleaf, sedge
  const NAMES = ["rice", "barnyard grass", "broadleaf", "sedge"];
  const view = $("view"), ctx = view.getContext("2d", { willReadFrequently: true });

  // ---------------------------------------------------------------------------------------------- link
  let ws = null, tel = null, lastPong = 0, rtt = null, pingId = 0, pingSent = new Map(), wsOpen = false;
  function connect() {
    ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
    ws.onopen = () => { wsOpen = true; setLink(); };
    ws.onclose = () => { wsOpen = false; setLink(); setTimeout(connect, 1000); };
    ws.onerror = () => ws.close();
    ws.onmessage = ev => {
      const m = JSON.parse(ev.data);
      if (m.t === "tel") { tel = m; render(); }
      else if (m.t === "pong") { const t0 = pingSent.get(m.id); if (t0) { rtt = performance.now() - t0; pingSent.delete(m.id); } lastPong = performance.now(); }
      else if (m.t === "info") { $("event").textContent = m.msg; }
    };
  }
  const send = obj => { if (wsOpen) ws.send(JSON.stringify(obj)); };
  setInterval(() => {                                  // keep-alive: the firmware pauses auto mode without it
    if (!wsOpen) return;
    pingSent.set(++pingId, performance.now());
    if (pingSent.size > 20) pingSent.delete(pingSent.keys().next().value);
    send({ t: "ping", id: pingId });
    setLink();
  }, 200);
  function setLink() {
    const el = $("link");
    if (!wsOpen) { el.textContent = "offline"; el.className = "pill bad"; return; }
    const stale = performance.now() - lastPong > 1000;
    el.textContent = stale ? "no reply" : `online ${rtt ? rtt.toFixed(0) + " ms" : ""}`;
    el.className = "pill " + (stale ? "warn" : "ok");
  }

  // ---------------------------------------------------------------------------------------------- telemetry
  function render() {
    $("mode").textContent = tel.mode;
    $("phase").textContent = tel.cycle !== "-" ? tel.cycle : tel.phase;
    $("pulled").textContent = tel.pulled;
    $("vbat").textContent = tel.vbat.toFixed(1) + " V";
    $("speed").textContent = tel.v.toFixed(2) + " m/s";
    $("rtt").textContent = tel.link ? (rtt ? rtt.toFixed(0) + " ms" : "ok") : "LOST";
    $("event").textContent = tel.fault ? "FAULT: " + tel.fault : tel.event;
    $("btnManual").classList.toggle("active", tel.mode === "manual");
    $("btnAuto").classList.toggle("active", tel.mode === "auto");
    $("manualControls").classList.toggle("disabled", tel.mode !== "manual");
    $("tapHint").classList.toggle("hidden", tel.mode !== "manual" || tel.cycle !== "-");
    $("btnGrip").classList.toggle("on", tel.grip);
  }

  // ---------------------------------------------------------------------------------------------- buttons
  $("btnStop").onclick = () => send({ t: "stop" });
  $("btnManual").onclick = () => send({ t: "mode", m: "manual" });
  $("btnAuto").onclick = () => send({ t: "mode", m: "auto", length: parseFloat($("rowLen").value) || 8 });
  $("btnGrip").onclick = () => send({ t: "grip", closed: !(tel && tel.grip) });
  document.querySelectorAll("[data-arm]").forEach(b => b.onclick = () => send({ t: "arm", pose: b.dataset.arm }));
  document.querySelectorAll("[data-jog]").forEach(b => b.onclick = () => {
    const [x, y, z] = b.dataset.jog.split(",").map(Number); send({ t: "jog", x, y, z });
  });

  // ---------------------------------------------------------------------------------------------- joystick
  const joy = $("joy"), knob = $("knob");
  let joyV = 0, joyW = 0, joyActive = false;
  function joyMove(e) {
    const r = joy.getBoundingClientRect(), R = r.width / 2;
    let dx = (e.clientX - r.left - R) / R, dy = (e.clientY - r.top - R) / R;
    const n = Math.hypot(dx, dy); if (n > 1) { dx /= n; dy /= n; }
    knob.style.left = `${33 + dx * 33}%`; knob.style.top = `${33 + dy * 33}%`;
    joyV = -dy * 0.30; joyW = -dx * 0.35;                         // limits of the firmware (m/s, rad/s)
  }
  joy.addEventListener("pointerdown", e => { joyActive = true; joy.setPointerCapture(e.pointerId); joyMove(e); });
  joy.addEventListener("pointermove", e => { if (joyActive) joyMove(e); });
  const joyEnd = () => { joyActive = false; joyV = joyW = 0; knob.style.left = knob.style.top = "33%"; send({ t: "drive", v: 0, w: 0 }); };
  joy.addEventListener("pointerup", joyEnd); joy.addEventListener("pointercancel", joyEnd);
  setInterval(() => { if (joyActive) send({ t: "drive", v: +joyV.toFixed(3), w: +joyW.toFixed(3) }); }, 50);  // 20 Hz

  // ---------------------------------------------------------------------------------------------- tap to pull
  view.addEventListener("click", e => {
    if (!tel || tel.mode !== "manual" || !lastFrame) return;
    const r = view.getBoundingClientRect();
    let u = (e.clientX - r.left) / r.width * view.width, v = (e.clientY - r.top) / r.height * view.height;
    // snap to the nearest detected weed stem (boxes are centred on the stem) if one is close
    let best = null, bd = 40;
    for (const b of lastBoxes) {
      if (b[0] === 0) continue;
      const cu = (b[2] + b[4]) / 2, cv = (b[3] + b[5]) / 2, d = Math.hypot(cu - u, cv - v);
      if (d < bd) { bd = d; best = [cu, cv]; }
    }
    if (best) [u, v] = best;
    send({ t: "pick_px", u, v, ts: lastFrame.ts });
  });

  // ---------------------------------------------------------------------------------------------- camera + detector
  let detector = null, lastBoxes = [], lastFrame = null, nFrames = 0, tFps = performance.now(), detMs = 0;
  (async () => {
    try {
      ort.env.wasm.numThreads = 1;
      ort.env.wasm.wasmPaths = "vendor/";
      detector = await new WeedDetect.Detector(ort).load("model/weeds.onnx");
      $("det").textContent = "detector: ready";
    } catch (err) {
      $("det").textContent = "detector: not available (" + err.message + ")";
    }
  })();
  $("classes").innerHTML = NAMES.map((n, i) => `<span class="sw" style="background:${COLORS[i]}"></span>${n}`).join("");

  async function loop() {
    while (true) {
      const t0 = performance.now();
      try {
        const r = await fetch(`${CAM}/capture.jpg?${Date.now()}`, { cache: "no-store" });
        if (!r.ok) throw new Error(r.status);
        const ts = Number(r.headers.get("X-Capture-Us") || 0);
        const bmp = await createImageBitmap(await r.blob());
        ctx.drawImage(bmp, 0, 0, view.width, view.height);
        $("camMsg").classList.add("hidden");
        lastFrame = { ts };
        if (detector) {
          const td = performance.now();
          const img = ctx.getImageData(0, 0, view.width, view.height);
          lastBoxes = await detector.detect(img.data, view.width, view.height);
          detMs = performance.now() - td;
          send({ t: "det", ts, w: view.width, h: view.height,
                 boxes: lastBoxes.map(b => [b[0], +b[1].toFixed(3), ...b.slice(2).map(v => +v.toFixed(1))]) });
        }
        drawBoxes();
        nFrames++;
        if (performance.now() - tFps > 2000) {
          $("fps").textContent = `${(nFrames * 1000 / (performance.now() - tFps)).toFixed(1)} fps · detect ${detMs.toFixed(0)} ms`;
          nFrames = 0; tFps = performance.now();
        }
      } catch (err) {
        $("camMsg").textContent = "camera not reachable at " + CAM; $("camMsg").classList.remove("hidden");
        await new Promise(r => setTimeout(r, 1000));
      }
      const dt = performance.now() - t0;
      await new Promise(r => setTimeout(r, Math.max(0, 200 - dt)));   // up to 5 frames/s
    }
  }
  function drawBoxes() {
    ctx.lineWidth = 2; ctx.font = "12px system-ui";
    for (const [c, s, x1, y1, x2, y2] of lastBoxes) {
      ctx.strokeStyle = COLORS[c]; ctx.fillStyle = COLORS[c];
      if (c === 0) {                                   // rice: small ring on the hill centre
        ctx.beginPath(); ctx.arc((x1 + x2) / 2, (y1 + y2) / 2, 4, 0, 2 * Math.PI); ctx.stroke();
      } else {
        ctx.strokeRect(x1, y1, x2 - x1, y2 - y1);
        ctx.fillText(`${NAMES[c]} ${(s * 100).toFixed(0)}%`, x1, Math.max(10, y1 - 3));
      }
    }
  }
  connect();
  loop();
})();

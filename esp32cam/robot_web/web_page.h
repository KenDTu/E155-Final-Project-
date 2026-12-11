// web_page.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// The control page served by robot_web.ino at http://192.168.4.1/
//
// What the page does:
//   * "Manual Drive" / "Object Tracking" buttons choose the mode.
//   * Manual Drive has two controls (switch at the top of the drive card):
//       Joystick: up/down = forward/back, left/right = turn (or strafe).
//       D-pad:    4 hold-to-move buttons that crab walk: up/down = forward/back,
//                 left/right = slide sideways without turning (mecanum).
//     W A S D / arrow keys work too and follow the selected control.
//   * Every 100 ms it calls /cmd?m=<M|T>&x=<vx>&y=<vy>&r=<wz> . That request is
//     also the heartbeat: if it stops (page closed, phone locked, Wi-Fi lost),
//     the ESP32 zeroes the joystick after 500 ms.
//   * The answer of /cmd is the STM32's status (mode it is really in, box,
//     command, motors), shown under the joystick.
//   * The camera picture comes from http://<same address>:81/stream .

#pragma once

static const char WEB_PAGE[] = R"rawliteral(<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no">
<title>E155 Robot</title>
<style>
  :root { --bg:#f4f6fa; --card:#fff; --ink:#1d2330; --mute:#6b7385; --line:#d9dee8;
          --acc:#1f5fbf; --acc2:#1b7f3b; --bad:#c0392b; --warn:#b8860b; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;
         background:var(--bg); color:var(--ink); -webkit-user-select:none; user-select:none; }
  main { max-width:560px; margin:0 auto; padding:12px 16px 24px; }
  header { display:flex; align-items:center; justify-content:space-between; gap:8px; }
  h1 { font-size:1.25rem; margin:4px 0; }
  .pill { font-size:.8rem; padding:3px 9px; border-radius:999px; background:#e6e9f0; color:var(--mute); white-space:nowrap; }
  .pill.ok { background:#e3f3e8; color:var(--acc2); } .pill.bad { background:#f9e3e0; color:var(--bad); }
  .modes { display:grid; grid-template-columns:1fr 1fr; gap:10px; margin:10px 0; }
  .modes button { font:inherit; font-weight:600; font-size:1rem; padding:14px 8px; border-radius:12px;
                  border:2px solid var(--line); background:var(--card); color:var(--ink); cursor:pointer; }
  .modes button.active { border-color:var(--acc); background:var(--acc); color:#fff; }
  .modes button.pending { border-color:var(--acc); border-style:dashed; }
  .card { background:var(--card); border:1px solid var(--line); border-radius:12px; padding:12px; margin-bottom:12px; }
  .camcard { padding:8px; }
  #cam { width:100%; height:30vh; max-height:300px; background:#222; border-radius:8px; display:block; object-fit:contain; }
  #cam.none { display:none; }
  #camMsg { color:var(--mute); font-size:.85rem; }
  #camMsg:empty { display:none; }
  .drive { display:flex; flex-direction:column; align-items:center; gap:10px; }
  #joy { position:relative; width:min(56vw,30vh,240px); height:min(56vw,30vh,240px); border-radius:50%;
         background:radial-gradient(circle,#eef2f9 0%,#dfe5f0 100%); border:2px solid var(--line); touch-action:none; }
  #joy::before, #joy::after { content:""; position:absolute; background:var(--line); }
  #joy::before { left:50%; top:8%; bottom:8%; width:2px; transform:translateX(-1px); }
  #joy::after  { top:50%; left:8%; right:8%; height:2px; transform:translateY(-1px); }
  #knob { position:absolute; width:34%; height:34%; left:33%; top:33%; border-radius:50%; z-index:1;
          background:var(--acc); box-shadow:0 3px 10px rgba(0,0,0,.25); }
  #joy.off { opacity:.35; } #joy.off #knob { background:var(--mute); }
  #joyHint { font-size:.85rem; color:var(--mute); text-align:center; min-height:1.2em; }
  .seg { display:grid; grid-template-columns:1fr 1fr; width:100%; border:1px solid var(--line); border-radius:10px; overflow:hidden; }
  .seg button { font:inherit; font-size:.92rem; padding:8px; border:0; background:var(--card); color:var(--ink); cursor:pointer; }
  .seg button.on { background:#e8effa; color:var(--acc); font-weight:600; }
  #pad { display:grid; grid-template-columns:repeat(3,1fr); grid-template-rows:repeat(3,1fr); gap:8px;
         width:min(56vw,30vh,240px); height:min(56vw,30vh,240px); touch-action:none; }
  #pad button { font-size:1.6rem; border:2px solid var(--line); border-radius:14px; background:#eef2f9; color:var(--acc);
                cursor:pointer; touch-action:none; -webkit-tap-highlight-color:transparent; }
  #pad button.held { background:var(--acc); color:#fff; border-color:var(--acc); }
  #pad .mid { display:flex; align-items:center; justify-content:center; font-size:.8rem; color:var(--mute); text-align:center; }
  #pad.off { opacity:.35; pointer-events:none; }
  .hide { display:none !important; }
  #camMsg { cursor:pointer; }
  .row { display:flex; align-items:center; justify-content:space-between; gap:12px; width:100%; font-size:.95rem; }
  .row input[type=range] { flex:1; }
  table { width:100%; border-collapse:collapse; font-size:.92rem; }
  td { padding:4px 0; border-bottom:1px solid #eef0f4; } td:last-child { text-align:right; font-variant-numeric:tabular-nums; }
  .good { color:var(--acc2); font-weight:600; } .badtxt { color:var(--bad); font-weight:600; } .warn { color:var(--warn); font-weight:600; }
  .hint { margin:8px 0 0; font-size:13px; line-height:1.4; color:var(--warn); }
  .cardhead { display:flex; justify-content:space-between; align-items:baseline; margin-bottom:8px; font-weight:600; }
  .cardhead span { font-weight:400; font-size:.8rem; color:var(--mute); }
  .wheels { display:grid; grid-template-columns:1fr 1fr; gap:8px; }
  .wheel { border:1px solid #eef0f4; border-radius:10px; padding:8px 10px; }
  .wtop { display:flex; justify-content:space-between; align-items:baseline; }
  .wname { font-size:.8rem; color:var(--mute); }
  .wval { font-size:1.35rem; font-weight:600; font-variant-numeric:tabular-nums; }
  .wbar { position:relative; height:6px; background:#eef0f4; border-radius:3px; margin:6px 0 4px; overflow:hidden; }
  .wbar::before { content:""; position:absolute; left:50%; top:0; bottom:0; width:1px; background:var(--line); }
  .wbar i { position:absolute; top:0; bottom:0; background:var(--acc); }
  .wbar i.rev { background:var(--warn); }
  .wsub { font-size:.75rem; color:var(--mute); font-variant-numeric:tabular-nums; }
</style>
</head>
<body>
<main>
  <header>
    <h1>E155 Robot</h1>
    <span id="linkPill" class="pill">connecting…</span>
  </header>

  <div class="modes">
    <button id="btnManual" type="button">Manual Drive</button>
    <button id="btnTrack" type="button">Object Tracking</button>
  </div>

  <div class="card camcard">
    <img id="cam" alt="">
    <div id="camMsg"></div>
  </div>

  <div class="card drive">
    <div class="seg">
      <button id="ctlJoy" type="button">Joystick</button>
      <button id="ctlPad" type="button">D-pad (crab walk)</button>
    </div>
    <div id="joy"><div id="knob"></div></div>
    <div id="pad" class="hide">
      <span></span><button type="button" data-x="0" data-y="1" aria-label="forward">&#9650;</button><span></span>
      <button type="button" data-x="-1" data-y="0" aria-label="slide left">&#9664;</button>
      <span class="mid">crab<br>walk</span>
      <button type="button" data-x="1" data-y="0" aria-label="slide right">&#9654;</button>
      <span></span><button type="button" data-x="0" data-y="-1" aria-label="back">&#9660;</button><span></span>
    </div>
    <div id="joyHint"></div>
    <div class="row" id="strafeRow">
      <label for="strafe">Left/right strafes (mecanum) instead of turning</label>
      <input id="strafe" type="checkbox">
    </div>
    <div class="row">
      <label for="speed">Max speed</label>
      <input id="speed" type="range" min="20" max="100" step="5" value="60">
      <span id="speedVal">60%</span>
    </div>
  </div>

  <div class="card">
    <div class="cardhead">Wheel speed <span id="wUnits">rev/s · sign = commanded direction</span></div>
    <div class="wheels" id="wheels">
      <div class="wheel" id="w0"><div class="wtop"><span class="wname">front-left</span><span class="wval">–</span></div><div class="wbar"><i></i></div><div class="wsub">–</div></div>
      <div class="wheel" id="w1"><div class="wtop"><span class="wname">front-right</span><span class="wval">–</span></div><div class="wbar"><i></i></div><div class="wsub">–</div></div>
      <div class="wheel" id="w2"><div class="wtop"><span class="wname">rear-left</span><span class="wval">–</span></div><div class="wbar"><i></i></div><div class="wsub">–</div></div>
      <div class="wheel" id="w3"><div class="wtop"><span class="wname">rear-right</span><span class="wval">–</span></div><div class="wbar"><i></i></div><div class="wsub">–</div></div>
    </div>
    <p id="wheelHint" class="hint" hidden></p>
  </div>

  <div class="card">
    <table>
      <tr><td>STM32 mode</td><td id="sMode">–</td></tr>
      <tr><td>HuskyLens</td><td id="sHusky">–</td></tr>
      <tr><td>Object</td><td id="sObj">–</td></tr>
      <tr><td>Command vx / vy / wz</td><td id="sCmd">–</td></tr>
      <tr><td>Motors</td><td id="sMotors">–</td></tr>
      <tr><td>UART from STM32</td><td id="sLink">–</td></tr>
      <tr><td>STM32 running for</td><td id="sUp">–</td></tr>
    </table>
    <p id="linkHint" class="hint" hidden></p>
  </div>
</main>

<script>
(() => {
  const $ = id => document.getElementById(id);
  let mode = 'M';            // what the user asked for
  let stmMode = null;        // what the STM32 reports
  let jx = 0, jy = 0;        // joystick -1..1 (x right, y up)
  let keyX = 0, keyY = 0;    // keyboard -1..1
  let padX = 0, padY = 0;    // D-pad -1, 0, 1
  let ctl = 'joy';           // 'joy' or 'pad'
  try { if (localStorage.getItem('ctl') === 'pad') ctl = 'pad'; } catch (e) {}
  let busy = false, fails = 0;

  // ---------- camera (port 81) ----------
  const cam = $('cam');
  const camUrl = () => location.protocol + '//' + location.hostname + ':81/stream?t=' + Date.now();
  cam.onerror = () => { cam.classList.add('none'); $('camMsg').textContent = 'No camera picture (port 81). Tap here to retry. Driving still works.'; };
  cam.onload  = () => { cam.classList.remove('none'); $('camMsg').textContent = ''; };
  $('camMsg').onclick = () => { $('camMsg').textContent = 'Connecting to camera…'; cam.src = camUrl(); };
  if (location.protocol.startsWith('http')) cam.src = camUrl();

  // ---------- mode buttons ----------
  function setMode(m) { mode = m; drawModes(); send(); }
  $('btnManual').onclick = () => setMode('M');
  $('btnTrack').onclick  = () => setMode('T');
  function drawModes() {
    for (const [id, m] of [['btnManual', 'M'], ['btnTrack', 'T']]) {
      const b = $(id);
      b.classList.toggle('active', stmMode === m);                   // confirmed by the STM32
      b.classList.toggle('pending', mode === m && stmMode !== m);    // asked, not confirmed yet
    }
    const manual = mode === 'M';
    $('ctlJoy').classList.toggle('on', ctl === 'joy');
    $('ctlPad').classList.toggle('on', ctl === 'pad');
    $('joy').classList.toggle('hide', ctl !== 'joy');
    $('pad').classList.toggle('hide', ctl !== 'pad');
    $('strafeRow').classList.toggle('hide', ctl !== 'joy');
    $('joy').classList.toggle('off', !manual);
    $('pad').classList.toggle('off', !manual);
    $('joyHint').textContent = !manual ? 'Object Tracking: the robot slides sideways and forward/back to keep the object centered'
                             : ctl === 'joy' ? 'Drag the dot (or use W A S D / arrow keys)'
                             : 'Hold a button to drive or slide sideways (or W A S D)';
    if (!manual) { center(); releasePad(); }
  }

  // ---------- joystick ----------
  const joy = $('joy'), knob = $('knob');
  let dragging = false;
  function place(px, py) {   // px, py in -1..1
    knob.style.left = (33 + px * 33) + '%';
    knob.style.top  = (33 - py * 33) + '%';
  }
  function center() { jx = 0; jy = 0; place(0, 0); }
  function fromEvent(e) {
    const r = joy.getBoundingClientRect();
    let x = (e.clientX - (r.left + r.width / 2)) / (r.width / 2);
    let y = -(e.clientY - (r.top + r.height / 2)) / (r.height / 2);
    const d = Math.hypot(x, y);
    if (d > 1) { x /= d; y /= d; }                 // stay inside the circle
    jx = Math.abs(x) < 0.08 ? 0 : x;               // small dead zone
    jy = Math.abs(y) < 0.08 ? 0 : y;
    place(x, y);
  }
  joy.addEventListener('pointerdown', e => {
    if (mode !== 'M') return;
    dragging = true; joy.setPointerCapture(e.pointerId); fromEvent(e); send();
  });
  joy.addEventListener('pointermove', e => { if (dragging) fromEvent(e); });
  for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture'])
    joy.addEventListener(ev, () => { if (dragging) { dragging = false; center(); send(); } });

  // ---------- keyboard ----------
  const keys = new Set();
  function readKeys() {
    keyX = (keys.has('d') || keys.has('arrowright') ? 1 : 0) - (keys.has('a') || keys.has('arrowleft') ? 1 : 0);
    keyY = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
  }
  addEventListener('keydown', e => { keys.add(e.key.toLowerCase()); readKeys(); });
  addEventListener('keyup',   e => { keys.delete(e.key.toLowerCase()); readKeys(); });
  addEventListener('blur', () => { keys.clear(); readKeys(); center(); });
  document.addEventListener('visibilitychange', () => { if (document.hidden) { keys.clear(); readKeys(); center(); } });

  // ---------- control switch + D-pad ----------
  function setCtl(c) {
    ctl = c; center(); releasePad();
    try { localStorage.setItem('ctl', c); } catch (e) {}
    drawModes(); send();
  }
  $('ctlJoy').onclick = () => setCtl('joy');
  $('ctlPad').onclick = () => setCtl('pad');
  function releasePad() {
    padX = 0; padY = 0;
    for (const b of document.querySelectorAll('#pad button')) b.classList.remove('held');
  }
  for (const b of document.querySelectorAll('#pad button')) {
    b.addEventListener('pointerdown', e => {
      if (mode !== 'M') return;
      e.preventDefault(); b.setPointerCapture(e.pointerId);
      releasePad(); b.classList.add('held');
      padX = +b.dataset.x; padY = +b.dataset.y; send();
    });
    for (const ev of ['pointerup', 'pointercancel', 'lostpointercapture'])
      b.addEventListener(ev, () => { if (b.classList.contains('held')) { releasePad(); send(); } });
    b.addEventListener('contextmenu', e => e.preventDefault());   // long press on phones
  }
  addEventListener('blur', releasePad);
  document.addEventListener('visibilitychange', () => { if (document.hidden) releasePad(); });

  // ---------- speed ----------
  $('speed').oninput = () => { $('speedVal').textContent = $('speed').value + '%'; };

  // ---------- talk to the ESP32 ----------
  function command() {
    if (mode !== 'M') return [0, 0, 0];
    const k = $('speed').value / 100;
    if (ctl === 'pad') {                             // crab walk: never turns
      const x = (padX || padY) ? padX : keyX, y = (padX || padY) ? padY : keyY;
      return [Math.round(y * 100 * k), Math.round(x * 100 * k), 0];
    }
    const x = dragging ? jx : keyX, y = dragging ? jy : keyY;
    const fwd = Math.round(y * 100 * k), side = Math.round(x * 100 * k);
    return $('strafe').checked ? [fwd, side, 0] : [fwd, 0, side];   // [vx, vy, wz]
  }
  async function send() {
    if (busy) return;                                // never pile up requests
    busy = true;
    const [vx, vy, wz] = command();
    try {
      const r = await fetch(`/cmd?m=${mode}&x=${vx}&y=${vy}&r=${wz}`, { cache: 'no-store' });
      if (!r.ok) throw new Error(r.status);
      show(await r.json());
      fails = 0;
    } catch (err) {
      if (++fails >= 3) { setPill('ESP32 not reachable', 'bad'); stmMode = null; drawModes(); }
    } finally { busy = false; }
  }
  setInterval(send, 100);

  function setPill(t, cls) { const p = $('linkPill'); p.textContent = t; p.className = 'pill ' + (cls || ''); }
  const RESETS = { B: 'power-on / brown-out', P: 'reset button', W: 'watchdog', S: 'software / debugger', L: 'low-power' };
  // What the ESP32 has heard on the UART, and a plain-language hint when it looks wrong.
  function showLink(l, ok) {
    const hint = $('linkHint');
    if (!l) { hint.hidden = true; return; }          // older ESP32 sketch
    $('sLink').innerHTML = `${l.good} lines ok, ` +
      (l.bad ? `<span class="badtxt">${l.bad} bad</span>` : '0 bad') + `, ${l.bytes} bytes`;
    $('sUp').textContent = l.up >= 0
      ? `${l.up} s (last reset: ${RESETS[l.rst] || 'unknown'})` + (l.restarts ? `, restarted ${l.restarts}×` : '')
      : '–';
    let msg = '';
    if (!ok && l.bytes === 0) {
      msg = 'The ESP32 has received nothing at all from the STM32. The STM32 is not running ' +
            '(no power, or held in reset), or the wire STM32 PB6 → ESP32 GPIO13 or the shared GND is missing.';
    } else if (!ok && l.good === 0) {
      msg = 'Bytes arrive but none are valid lines: usually a missing common GND between the ESP32 and the dev board, ' +
            'or a loose PB6 → GPIO13 wire.';
    } else if (!ok) {
      msg = `The STM32 was talking and went silent ${l.age >= 0 ? (l.age / 1000).toFixed(1) + ' s ago' : ''}: ` +
            'it froze or lost power. On battery this is almost always the supply sagging.';
    } else if (l.restarts > 0) {
      msg = `The STM32 has restarted ${l.restarts}× since the ESP32 started (last reason: ${RESETS[l.rst] || 'unknown'}). ` +
            'A power-on / brown-out restart while driving means the 5 V supply is dipping when the motors pull current.';
    }
    hint.textContent = msg;
    hint.hidden = !msg;
  }
  // Wheel speeds. Bars are scaled to the fastest speed seen so far (at least 2 rev/s).
  let wScale = 2;
  function showWheels(w) {
    const hint = $('wheelHint');
    let msg = '';
    for (let i = 0; i < 4; i++) {
      const el = $('w' + i), val = el.querySelector('.wval'), bar = el.querySelector('.wbar i'), sub = el.querySelector('.wsub');
      if (!w || w.ok !== 1) {
        val.textContent = '–'; bar.style.width = '0'; sub.textContent = '–';
        continue;
      }
      const rps = w.rps[i] / 100;
      wScale = Math.max(wScale, Math.abs(rps));
      val.textContent = (rps > 0 ? '+' : '') + rps.toFixed(2);
      const pct = Math.min(Math.abs(rps) / wScale, 1) * 50;
      bar.style.width = pct + '%';
      bar.style.left = rps >= 0 ? '50%' : (50 - pct) + '%';
      bar.className = rps < 0 ? 'rev' : '';
      sub.textContent = `${Math.round(rps * 60)} rpm · ticks ${w.cnt[i]}`;
    }
    if (!w) msg = 'No wheel speeds from the STM32.';
    else if (w.ok === 0) msg = 'The STM32 gets no encoder data from the FPGA: turn ON dev board SW7 switch 7 (MISO, FPGA P12 → PB4) and load the robot_top bitstream with quadrature_encoder.sv and speed_monitor.sv.';
    hint.textContent = msg;
    hint.hidden = !msg;
  }
  function show(s) {
    showLink(s.link, !!s.stm);
    showWheels(s.wheels);
    if (!s.stm) {                                    // ESP32 hears nothing from the STM32
      setPill('STM32 not answering', 'bad');
      stmMode = null; drawModes();
      for (const id of ['sMode', 'sHusky', 'sObj', 'sCmd', 'sMotors']) $(id).textContent = '–';
      return;
    }
    const t = s.stm;
    setPill('Connected', 'ok');
    stmMode = t.mode; drawModes();
    $('sMode').textContent = t.mode === 'T' ? 'Object Tracking' : 'Manual Drive';
    $('sHusky').innerHTML = t.husky ? '<span class="good">connected</span>' : '<span class="badtxt">not answering</span>';
    $('sObj').innerHTML = t.found ? `seen at x=${t.x}, width ${t.w}` : '<span class="warn">not seen</span>';
    $('sCmd').textContent = `${t.vx} / ${t.vy} / ${t.wz}`;
    $('sMotors').innerHTML = t.en ? '<span class="good">allowed</span>' : '<span class="badtxt">STOPPED (SW2)</span>';
  }

  center(); drawModes();
})();
</script>
</body>
</html>
)rawliteral";

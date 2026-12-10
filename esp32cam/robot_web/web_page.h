// web_page.h
// Ivan Jimenez Pineda and Ken Tu, E155 Final Project
// The control page served by robot_web.ino at http://192.168.4.1/
//
// What the page does:
//   * "Manual Drive" / "Object Tracking" buttons choose the mode.
//   * A touch/mouse joystick (or W A S D / arrow keys) drives in Manual Drive.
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
  .row { display:flex; align-items:center; justify-content:space-between; gap:12px; width:100%; font-size:.95rem; }
  .row input[type=range] { flex:1; }
  table { width:100%; border-collapse:collapse; font-size:.92rem; }
  td { padding:4px 0; border-bottom:1px solid #eef0f4; } td:last-child { text-align:right; font-variant-numeric:tabular-nums; }
  .good { color:var(--acc2); font-weight:600; } .badtxt { color:var(--bad); font-weight:600; } .warn { color:var(--warn); font-weight:600; }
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
    <div id="joy"><div id="knob"></div></div>
    <div id="joyHint"></div>
    <div class="row">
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
    <table>
      <tr><td>STM32 mode</td><td id="sMode">–</td></tr>
      <tr><td>HuskyLens</td><td id="sHusky">–</td></tr>
      <tr><td>Object</td><td id="sObj">–</td></tr>
      <tr><td>Command vx / vy / wz</td><td id="sCmd">–</td></tr>
      <tr><td>Wheel rev/s α β γ δ</td><td id="sWheels">–</td></tr>
      <tr><td>Motors</td><td id="sMotors">–</td></tr>
    </table>
  </div>
</main>

<script>
(() => {
  const $ = id => document.getElementById(id);
  let mode = 'M';            // what the user asked for
  let stmMode = null;        // what the STM32 reports
  let jx = 0, jy = 0;        // joystick -1..1 (x right, y up)
  let keyX = 0, keyY = 0;    // keyboard -1..1
  let busy = false, fails = 0;

  // ---------- camera (port 81) ----------
  const cam = $('cam');
  cam.onerror = () => { cam.classList.add('none'); $('camMsg').textContent = 'No camera stream (port 81). Driving still works.'; };
  cam.onload  = () => { cam.classList.remove('none'); $('camMsg').textContent = ''; };
  if (location.protocol.startsWith('http')) cam.src = location.protocol + '//' + location.hostname + ':81/stream';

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
    $('joy').classList.toggle('off', !manual);
    $('joyHint').textContent = manual ? 'Drag the dot (or use W A S D / arrow keys)'
                                      : 'Object Tracking: the robot follows the learned object';
    if (!manual) center();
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

  // ---------- speed ----------
  $('speed').oninput = () => { $('speedVal').textContent = $('speed').value + '%'; };

  // ---------- talk to the ESP32 ----------
  function command() {
    if (mode !== 'M') return [0, 0, 0];
    const k = $('speed').value / 100;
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
  function show(s) {
    if (!s.stm) {                                    // ESP32 hears nothing from the STM32
      setPill('STM32 not answering', 'bad');
      stmMode = null; drawModes();
      for (const id of ['sMode', 'sHusky', 'sObj', 'sCmd', 'sWheels', 'sMotors']) $(id).textContent = '–';
      return;
    }
    const t = s.stm;
    setPill('Connected', 'ok');
    stmMode = t.mode; drawModes();
    $('sMode').textContent = t.mode === 'T' ? 'Object Tracking' : 'Manual Drive';
    $('sHusky').innerHTML = t.husky ? '<span class="good">connected</span>' : '<span class="badtxt">not answering</span>';
    $('sObj').innerHTML = t.found ? `seen at x=${t.x}, width ${t.w}` : '<span class="warn">not seen</span>';
    $('sCmd').textContent = `${t.vx} / ${t.vy} / ${t.wz}`;
    $('sWheels').textContent =
      [t.ra, t.rb, t.rg, t.rd].map(v => (v/100).toFixed(2)).join('  ');
    $('sMotors').innerHTML = t.en ? '<span class="good">allowed</span>' : '<span class="badtxt">STOPPED (SW2)</span>';
  }

  center(); drawModes();
})();
</script>
</body>
</html>
)rawliteral";

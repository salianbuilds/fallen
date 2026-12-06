#pragma once
#include <Arduino.h>

const char DASHBOARD_HTML[] PROGMEM = R"RAWHTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>FALLEN // rover</title>
<style>
  :root{
    --bg:#070a0c; --panel:#0d1216; --edge:#1d2a32; --green:#2bff88;
    --green-dim:#1a6b45; --amber:#ffb020; --red:#ff4d4d; --txt:#c9d6dd;
  }
  *{box-sizing:border-box; -webkit-tap-highlight-color:transparent;}
  html,body{margin:0;height:100%;background:var(--bg);color:var(--txt);
    font:13px/1.4 ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;overflow:hidden;}
  #app{display:grid;grid-template-columns:1fr 300px;grid-template-rows:34px 1fr;height:100%;}
  header{grid-column:1/3;display:flex;align-items:center;gap:14px;padding:0 12px;
    border-bottom:1px solid var(--edge);background:var(--panel);letter-spacing:.14em;}
  header b{color:var(--green);} header .sp{flex:1;}
  .pill{border:1px solid var(--edge);border-radius:3px;padding:2px 7px;font-size:11px;}
  .ok{color:var(--green);border-color:var(--green-dim);} .warn{color:var(--amber);} .bad{color:var(--red);}
  #stage{position:relative;background:#000;overflow:hidden;min-height:0;}
  #fpv{width:100%;height:100%;object-fit:contain;display:block;}
  #cross{position:absolute;inset:0;pointer-events:none;}
  #cross i{position:absolute;background:rgba(43,255,136,.75);}
  #cross .h{left:calc(50% - 14px);top:50%;width:28px;height:1px;}
  #cross .v{top:calc(50% - 14px);left:50%;height:28px;width:1px;}
  #cross .b{left:50%;top:50%;width:0;height:0;border:1px solid rgba(43,255,136,.55);
    border-radius:50%;transform:translate(-50%,-50%);width:38px;height:38px;background:none;}
  #tofTag{position:absolute;left:50%;top:calc(50% + 30px);transform:translateX(-50%);
    color:var(--green);font-size:12px;background:rgba(0,0,0,.5);padding:1px 6px;border-radius:2px;}
  aside{border-left:1px solid var(--edge);background:var(--panel);overflow-y:auto;padding:10px 12px 24px;}
  h2{font-size:10px;letter-spacing:.18em;color:#68808c;margin:16px 0 7px;font-weight:600;text-transform:uppercase;}
  h2:first-child{margin-top:2px;}
  .row{display:flex;justify-content:space-between;gap:8px;padding:3px 0;}
  .row span:last-child{color:var(--green);}
  #radar{width:100%;height:auto;display:block;background:#060b0a;border:1px solid var(--edge);border-radius:3px;}
  .bar{height:5px;background:#121b20;border-radius:2px;overflow:hidden;margin:4px 0 2px;}
  .bar i{display:block;height:100%;width:0;background:var(--green);transition:width .2s;}
  input[type=range]{-webkit-appearance:none;width:100%;height:22px;background:none;}
  input[type=range]::-webkit-slider-runnable-track{height:3px;background:#1d2a32;border-radius:2px;}
  input[type=range]::-webkit-slider-thumb{-webkit-appearance:none;width:14px;height:14px;
    border-radius:50%;background:var(--green);margin-top:-6px;}
  input[type=range]::-moz-range-track{height:3px;background:#1d2a32;}
  input[type=range]::-moz-range-thumb{width:14px;height:14px;border:0;border-radius:50%;background:var(--green);}
  .toggle{display:flex;align-items:center;justify-content:space-between;margin-top:6px;
    border:1px solid var(--edge);border-radius:3px;padding:7px 9px;cursor:pointer;user-select:none;}
  .toggle.on{border-color:var(--green-dim);color:var(--green);}
  #pads{position:absolute;left:0;right:0;bottom:0;height:150px;display:flex;
    justify-content:space-between;padding:0 14px 12px;pointer-events:none;}
  .pad{width:120px;height:120px;border-radius:50%;border:1px solid rgba(43,255,136,.35);
    position:relative;pointer-events:auto;touch-action:none;background:rgba(6,12,10,.35);}
  .pad .knob{position:absolute;left:50%;top:50%;width:44px;height:44px;border-radius:50%;
    transform:translate(-50%,-50%);background:rgba(43,255,136,.18);border:1px solid var(--green);}
  .pad .lbl{position:absolute;bottom:-16px;width:100%;text-align:center;font-size:10px;color:#5b7180;}
  @media (max-width:820px){
    #app{grid-template-columns:1fr;grid-template-rows:34px 1fr 46vh;}
    aside{border-left:0;border-top:1px solid var(--edge);}
  }
</style>
</head>
<body>
<div id="app">
  <header>
    <b>FALLEN</b>
    <span class="pill" id="linkPill">LINK --</span>
    <span class="pill" id="batPill">BAT --</span>
    <span class="pill" id="imuPill">IMU --</span>
    <span class="sp"></span>
    <span class="pill" id="fpsPill">0 fps</span>
  </header>

  <section id="stage">
    <img id="fpv" src="/stream" alt="FPV feed">
    <div id="cross"><i class="h"></i><i class="v"></i><i class="b"></i></div>
    <div id="tofTag">--- mm</div>
    <div id="pads">
      <div class="pad" id="padL"><div class="knob"></div><div class="lbl">LEFT</div></div>
      <div class="pad" id="padR"><div class="knob"></div><div class="lbl">RIGHT</div></div>
    </div>
  </section>

  <aside>
    <h2>Range sweep</h2>
    <canvas id="radar" width="540" height="300"></canvas>
    <div class="toggle" id="scanBtn"><span>Auto 180&deg; scan</span><span id="scanState">OFF</span></div>

    <h2>Pan / tilt</h2>
    <div class="row"><span>PAN</span><span id="panVal">90&deg;</span></div>
    <input type="range" id="pan" min="0" max="180" value="90" step="1">
    <div class="row"><span>TILT</span><span id="tiltVal">20&deg;</span></div>
    <input type="range" id="tilt" min="-20" max="80" value="20" step="1">

    <h2>Telemetry</h2>
    <div class="row"><span>Battery</span><span id="vbat">--</span></div>
    <div class="bar"><i id="vbar"></i></div>
    <div class="row"><span>Pitch</span><span id="pitch">--</span></div>
    <div class="row"><span>Roll</span><span id="roll">--</span></div>
    <div class="row"><span>Yaw</span><span id="yaw">--</span></div>
    <div class="row"><span>Distance</span><span id="dist">--</span></div>
    <div class="row"><span>Tracks</span><span id="tracks">-- / --</span></div>
    <div class="row"><span>Fault</span><span id="fault">--</span></div>

    <h2>Drive</h2>
    <div class="row"><span>Left rpm</span><span id="lRpm">0</span></div>
    <div class="row"><span>Right rpm</span><span id="rRpm">0</span></div>
    <div class="toggle" id="stopBtn"><span>EMERGENCY STOP</span><span>&#9632;</span></div>
  </aside>
</div>

<script>
(function(){
  "use strict";
  const $ = id => document.getElementById(id);
  let ws = null, connected = false, lastFrame = performance.now(), frames = 0;
  const state = { radar: new Array(91).fill(8190), scan: false, pan: 90, tilt: 20 };

  // ---------------------------------------------------------------- sockets
  function connect(){
    ws = new WebSocket((location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws");
    ws.onopen = () => { connected = true; $("linkPill").className = "pill ok"; $("linkPill").textContent = "LINK OK"; };
    ws.onclose = () => { connected = false; $("linkPill").className = "pill bad"; $("linkPill").textContent = "LINK LOST"; setTimeout(connect, 1200); };
    ws.onmessage = ev => { try { applyTelemetry(JSON.parse(ev.data)); } catch(e){} };
  }
  function send(obj){ if (connected && ws.readyState === 1) ws.send(JSON.stringify(obj)); }

  // -------------------------------------------------------------- telemetry
  function applyTelemetry(t){
    if (t.v !== undefined){
      $("vbat").textContent = t.v.toFixed(2) + " V";
      $("batPill").textContent = "BAT " + t.v.toFixed(2) + "V";
      const pct = Math.max(0, Math.min(100, (t.v - 6.0) / (8.4 - 6.0) * 100));
      $("vbar").style.width = pct + "%";
      $("vbar").style.background = pct < 20 ? "var(--red)" : (pct < 45 ? "var(--amber)" : "var(--green)");
      $("batPill").className = "pill " + (pct < 20 ? "bad" : (pct < 45 ? "warn" : "ok"));
    }
    if (t.p !== undefined){ $("pitch").textContent = t.p.toFixed(1) + "\u00b0";
                            $("roll").textContent = t.r.toFixed(1) + "\u00b0";
                            $("yaw").textContent = t.y.toFixed(0) + "\u00b0";
                            $("imuPill").className = "pill ok"; $("imuPill").textContent = "IMU OK"; }
    if (t.d !== undefined){ $("dist").textContent = (t.d >= 8190 ? "--" : t.d + " mm");
                            $("tofTag").textContent = (t.d >= 8190 ? "--- mm" : t.d + " mm"); }
    if (t.pan !== undefined){
      state.pan = t.pan; state.tilt = t.tl;
      $("panVal").textContent = t.pan.toFixed(0) + "\u00b0";
      $("tiltVal").textContent = t.tl.toFixed(0) + "\u00b0";
      if (!sliderHeld) { $("pan").value = Math.round(t.pan); $("tilt").value = Math.round(t.tl); }
    }
    if (t.sl !== undefined){ $("lRpm").textContent = t.sl.toFixed(0); $("rRpm").textContent = t.sr.toFixed(0); }
    if (t.f !== undefined){ $("fault").textContent = t.f ? "DRV8833" : "none";
                            $("fault").className = t.f ? "bad" : ""; }
    if (t.tk !== undefined) $("tracks").textContent = t.tk[0] + " / " + t.tk[1];
    if (t.radar){ state.radar = t.radar; }
    if (t.sc !== undefined){ state.scan = !!t.sc; syncScan(); }
    if (t.fps !== undefined){
      frames = t.fps;
      $("fpsPill").textContent = t.fps + " fps";
    }
  }

  function syncScan(){
    const b = $("scanBtn");
    b.classList.toggle("on", state.scan);
    $("scanState").textContent = state.scan ? "ON" : "OFF";
  }

  // ------------------------------------------------------------------ radar
  const cv = $("radar"), ctx = cv.getContext("2d");
  const CX = cv.width / 2, CY = cv.height - 16, R = cv.height - 34;
  function drawRadar(){
    ctx.clearRect(0, 0, cv.width, cv.height);

    // graticule: full 180 degree arc with 1 m and 2 m rings
    ctx.strokeStyle = "#163025"; ctx.lineWidth = 1;
    for (let ring = 1; ring <= 2; ring++){
      const r = R * (ring === 1 ? 0.5 : 1.0);
      ctx.beginPath(); ctx.arc(CX, CY, r, Math.PI, 0); ctx.stroke();
    }
    for (let a = 0; a <= 180; a += 30){
      const rad = Math.PI * (1 - a / 180);
      ctx.beginPath(); ctx.moveTo(CX, CY);
      ctx.lineTo(CX + Math.cos(rad) * R, CY - Math.sin(rad) * R); ctx.stroke();
    }
    ctx.fillStyle = "#3c5c4c"; ctx.font = "11px monospace";
    ctx.fillText("1m", CX + 6, CY - R * 0.5 - 3);
    ctx.fillText("2m", CX + 6, CY - R - 3);

    // returns: one spoke per bin, lengthed by distance, coloured by proximity
    ctx.lineWidth = 2.2;
    for (let i = 0; i < state.radar.length; i++){
      const d = state.radar[i];
      if (d >= 8190) continue;
      const a = i / (state.radar.length - 1) * Math.PI;
      const rr = Math.min(1, d / 2000) * R;
      const x = CX - Math.cos(a) * rr, y = CY - Math.sin(a) * rr;
      const t = Math.min(1, d / 2000);
      ctx.strokeStyle = "rgba(" + Math.round(43 + 212 * t) + ",255," + Math.round(136 - 70 * t) + ",0.95)";
      ctx.beginPath(); ctx.moveTo(CX, CY); ctx.lineTo(x, y); ctx.stroke();
      ctx.fillStyle = ctx.strokeStyle;
      ctx.fillRect(x - 1.6, y - 1.6, 3.2, 3.2);
    }

    // sweep needle at the current pan angle
    const pa = Math.PI * (1 - state.pan / 180);
    const g = ctx.createLinearGradient(CX, CY, CX + Math.cos(pa) * R, CY - Math.sin(pa) * R);
    g.addColorStop(0, "rgba(43,255,136,0.05)");
    g.addColorStop(1, "rgba(43,255,136,0.75)");
    ctx.strokeStyle = g; ctx.lineWidth = 1.4;
    ctx.beginPath(); ctx.moveTo(CX, CY);
    ctx.lineTo(CX + Math.cos(pa) * R, CY - Math.sin(pa) * R); ctx.stroke();

    ctx.fillStyle = "#5b7180";
    ctx.fillText("0\u00b0", CX - R - 4, CY + 13);
    ctx.fillText("180\u00b0", CX + R - 12, CY + 13);
    requestAnimationFrame(drawRadar);
  }
  requestAnimationFrame(drawRadar);

  // -------------------------------------------------------------- joysticks
  const pads = { L: { el: $("padL"), x: 0, y: 0, id: null }, R: { el: $("padR"), x: 0, y: 0, id: null } };
  function padPoint(pad, ev){
    const r = pad.el.getBoundingClientRect();
    let dx = (ev.clientX - (r.left + r.width / 2)) / (r.width / 2);
    let dy = (ev.clientY - (r.top + r.height / 2)) / (r.height / 2);
    const m = Math.hypot(dx, dy);
    if (m > 1) { dx /= m; dy /= m; }
    pad.x = dx; pad.y = -dy;   // up = forward
    pad.el.querySelector(".knob").style.transform =
      "translate(calc(-50% + " + dx * 34 + "px), calc(-50% + " + dy * 34 + "px))";
  }
  function resetPad(pad){
    pad.x = 0; pad.y = 0; pad.id = null;
    pad.el.querySelector(".knob").style.transform = "translate(-50%,-50%)";
  }
  Object.values(pads).forEach(pad => {
    pad.el.addEventListener("pointerdown", ev => { pad.id = ev.pointerId; pad.el.setPointerCapture(ev.pointerId); padPoint(pad, ev); ev.preventDefault(); });
    pad.el.addEventListener("pointermove", ev => { if (pad.id === ev.pointerId) { padPoint(pad, ev); ev.preventDefault(); } });
    ["pointerup", "pointercancel", "pointerleave"].forEach(t =>
      pad.el.addEventListener(t, ev => { if (pad.id === ev.pointerId) { resetPad(pad); ev.preventDefault(); } }));
  });

  // 20 Hz control stream: left pad = left track, right pad = right track.
  setInterval(() => {
    send({ cmd: "drive", l: +(pads.L.y).toFixed(3), r: +(pads.R.y).toFixed(3) });
  }, 50);

  // -------------------------------------------------------------- keyboard
  const keys = Object.create(null);
  window.addEventListener("keydown", e => { keys[e.key.toLowerCase()] = true;
    if ([" ", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(e.key.toLowerCase())) e.preventDefault(); });
  window.addEventListener("keyup", e => { keys[e.key.toLowerCase()] = false; });

  setInterval(() => {
    let l = 0, r = 0, pan = 0, tilt = 0;
    if (keys["w"] || keys["arrowup"]) { l += 1; r += 1; }
    if (keys["s"] || keys["arrowdown"]) { l -= 1; r -= 1; }
    if (keys["a"] || keys["arrowleft"]) { l -= 0.6; r += 0.6; }
    if (keys["d"] || keys["arrowright"]) { l += 0.6; r -= 0.6; }
    if (keys["q"]) pan = -1;
    if (keys["e"]) pan = 1;
    if (keys["r"]) tilt = 1;
    if (keys["f"]) tilt = -1;
    if (l || r) send({ cmd: "drive", l: l, r: r });
    if (pan) send({ cmd: "pan", d: pan * 4 });
    if (tilt) send({ cmd: "tilt", d: tilt * 3 });
  }, 50);

  // ----------------------------------------------------------------- sliders
  let sliderHeld = false;
  ["pan", "tilt"].forEach(id => {
    const el = $(id);
    el.addEventListener("pointerdown", () => sliderHeld = true);
    el.addEventListener("pointerup", () => sliderHeld = false);
    el.addEventListener("input", () => {
      if (id === "pan") send({ cmd: "panabs", v: +el.value });
      else send({ cmd: "tiltabs", v: +el.value });
    });
  });

  $("scanBtn").addEventListener("click", () => { state.scan = !state.scan; syncScan(); send({ cmd: "scan", on: state.scan }); });
  $("stopBtn").addEventListener("click", () => send({ cmd: "stop" }));

  connect();
})();
</script>
</body>
</html>
)RAWHTML";

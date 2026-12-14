#pragma once
#include <pgmspace.h>

// Embedded Competition Pro HMI Dashboard (100% Offline, Runs on ESP32 Core 0)
const char WEB_UI_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>4-DOF Robot Arm PRO — Competition HMI</title>
<style>
  :root {
    --bg:#0b1120; --card:#162032; --border:#2b3a55; --text:#e2e8f0;
    --muted:#94a3b8; --accent:#38bdf8; --green:#22c55e; --amber:#f59e0b;
    --red:#ef4444; --purple:#a855f7;
  }
  *{box-sizing:border-box;margin:0;padding:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif}
  body{background:var(--bg);color:var(--text);padding:10px;max-width:1320px;margin:auto}
  header{display:flex;flex-wrap:wrap;gap:10px;align-items:center;justify-content:space-between;
         background:var(--card);border:1px solid var(--border);border-radius:12px;padding:12px 14px;margin-bottom:10px}
  h1{font-size:1.1rem;display:flex;align-items:center;gap:8px;flex-wrap:wrap}
  .sub{font-size:.76rem;color:var(--muted)}
  .badge{padding:3px 10px;border-radius:999px;font-weight:700;font-size:.76rem;background:#334155;color:#fff}
  .b-IDLE{background:#0284c7}.b-HOMING{background:#d97706}.b-MANUAL{background:#7c3aed}
  .b-TEACH{background:#0d9488}.b-AUTO_RUN,.b-COMP_AUTO{background:#16a34a}.b-AUTO_PAUSE{background:#ca8a04}.b-ESTOP{background:#dc2626}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(350px,1fr));gap:10px}
  .full{grid-column:1 / -1}
  .card{background:var(--card);border:1px solid var(--border);border-radius:12px;padding:12px}
  .card h2{font-size:.94rem;color:var(--accent);margin-bottom:8px;display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:6px}
  .row{display:flex;flex-wrap:wrap;gap:6px;align-items:center;margin-bottom:8px}
  button{background:#29374f;color:#fff;border:1px solid #415575;border-radius:7px;padding:7px 10px;
         font-weight:600;font-size:.8rem;cursor:pointer;transition:.1s}
  button:hover{filter:brightness(1.16)} button:active{transform:scale(.96)}
  .sm{padding:4px 7px;font-size:.74rem}
  .btn-p{background:#0284c7;border-color:#0369a1}
  .btn-g{background:#16a34a;border-color:#15803d}
  .btn-w{background:#d97706;border-color:#b45309}
  .btn-r{background:#dc2626;border-color:#b91c1c}
  .btn-v{background:#7c3aed;border-color:#6d28d9}
  .estop{padding:9px 16px;font-size:.92rem;letter-spacing:.5px;box-shadow:0 0 12px rgba(239,68,68,.5)}
  .kpis{display:grid;grid-template-columns:repeat(4,1fr);gap:6px;margin-bottom:8px}
  .kpi{background:#0b1120;border:1px solid var(--border);border-radius:8px;padding:6px;text-align:center}
  .kpi .lbl{font-size:.68rem;color:var(--muted)}
  .kpi .val{font-size:1.05rem;font-weight:700;color:#fff;font-variant-numeric:tabular-nums}
  .led{display:inline-flex;align-items:center;gap:4px;font-size:.74rem;padding:2px 7px;border-radius:6px;background:#0b1120;border:1px solid var(--border)}
  .dot{width:8px;height:8px;border-radius:50%;background:#475569}
  .dot.on{background:var(--red);box-shadow:0 0 6px var(--red)}
  .dot.ok{background:var(--green);box-shadow:0 0 6px var(--green)}
  canvas{width:100%;height:195px;background:#080d18;border:1px solid var(--border);border-radius:8px;display:block}
  input[type=number],input[type=text],select{background:#0b1120;color:#fff;border:1px solid var(--border);
         border-radius:6px;padding:5px 7px;font-size:.8rem}
  input[type=number]{width:62px}
  input[type=range]{accent-color:var(--accent)}
  .jog-grid{display:grid;grid-template-columns:repeat(3,1fr);gap:6px;margin-bottom:8px}
  .jog-grid button{padding:10px 6px}
  .tbl-wrap{overflow-x:auto;border:1px solid var(--border);border-radius:8px;background:#0b1120}
  table{width:100%;border-collapse:collapse;font-size:.78rem}
  th,td{border-bottom:1px solid #1e293b;padding:6px 5px;text-align:center;white-space:nowrap}
  th{color:var(--muted);font-weight:600;background:#111a2c}
  .ok-pill{color:#4ade80;font-weight:700}.no-pill{color:#f87171;font-weight:700}
  .banner{background:#0b1120;border:1px solid var(--border);border-radius:8px;padding:8px 12px;
          display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:8px;margin-bottom:8px}
  .pill-sel button.active{background:var(--accent);color:#0b1120;border-color:var(--accent)}
  #log{height:95px;overflow-y:auto;background:#080d18;border:1px solid var(--border);border-radius:8px;
       padding:7px;font-family:ui-monospace,Consolas,monospace;font-size:.75rem;color:#93c5fd;margin-top:6px}
</style>
</head>
<body>
<header>
  <div>
    <h1>🦾 4-DOF Robot Arm PRO <span id="stBadge" class="badge b-IDLE">IDLE</span></h1>
    <div class="sub">ESP32 Dual-Core (Direct AP) · Quintic S-Curve 4kHz · 3-Axis Keyboard Teleop</div>
  </div>
  <div class="row" style="margin:0">
    <button class="btn-w" onclick="sendCmd('G28')">🏠 HOME (G28)</button>
    <button class="btn-g" onclick="sendCmd('M17')">⚡ Enable</button>
    <button onclick="sendCmd('M18')">🔌 Disable</button>
    <button class="btn-r estop" onclick="sendCmd('!')">🛑 E-STOP</button>
    <button class="btn-p" onclick="sendCmd('M999')">🔄 RESET</button>
  </div>
</header>

<div class="grid">
  <!-- 1. COMPETITION 5-OBJECT PICK & PLACE (FULL WIDTH) -->
  <div class="card full">
    <h2>🏆 Competition 5-Object Pick &amp; Place (Manual Teach → Auto Safe-Z)
      <span class="sub">Tròn · Lập phương · Lục giác · Tam giác · Quả trứng</span>
    </h2>
    <div class="banner">
      <div>
        <span class="sub">Trạng thái:</span> <b id="cState" style="color:var(--accent)">IDLE</b>
        &nbsp;|&nbsp; <span class="sub">Pha:</span> <b id="cPhase">-</b>
        &nbsp;|&nbsp; <span class="sub">Tiến độ:</span> <b id="cProg">0/5</b>
      </div>
      <div>
        <span class="sub">Thời gian:</span> <b id="cTimer" style="color:var(--green);font-size:1.05rem">0.00 s</b>
      </div>
    </div>
    <div class="row">
      <button class="btn-g" onclick="sendCmd('COMP RUN ALL')">🚀 AUTO RUN ALL 5</button>
      <button class="btn-w" onclick="sendCmd('COMP PAUSE')">⏸ Pause</button>
      <button class="btn-p" onclick="sendCmd('COMP RESUME')">▶ Resume</button>
      <button class="btn-r" onclick="sendCmd('COMP STOP')">⏹ Stop</button>
      <button class="btn-v" onclick="sendCmd('COMP INTERP').then(refreshComp)">⚡ Nội suy khay (1→5)</button>
      <button onclick="sendCmd('COMP CHECK').then(refreshComp)">✅ Check IK</button>
      <button class="btn-p" onclick="sendCmd('COMP SAVE')">💾 Lưu Flash</button>
      <label class="sub" style="margin-left:auto">Safe-Z Clear:
        <input type="number" id="zClr" value="45" step="5" onchange="sendCmd('COMP CLEARANCE '+this.value).then(refreshComp)"> mm
      </label>
      <label class="sub">Soft-Land:
        <input type="number" id="preL" value="14" step="2" onchange="sendCmd('COMP PRELAND '+this.value).then(refreshComp)"> mm
      </label>
    </div>
    <div class="tbl-wrap">
      <table>
        <thead>
          <tr>
            <th>#</th><th>Vật thể</th><th>ON</th><th>Chế độ</th>
            <th>Điểm Gắp (PICK)</th><th>Điểm Thả Khay (PLACE)</th>
            <th>Góc kẹp (°)</th><th>IK</th><th>Chạy thử</th>
          </tr>
        </thead>
        <tbody id="compBody"></tbody>
      </table>
    </div>
  </div>

  <!-- 2. MANUAL FINE-JOG & KEYBOARD TELEOP -->
  <div class="card">
    <h2>🕹️ Manual Fine-Jog &amp; Keyboard Teleop
      <span class="row pill-sel" style="margin:0">
        <button class="sm" onclick="setStep(0.5,this)">0.5</button>
        <button class="sm" onclick="setStep(1,this)">1</button>
        <button class="sm active" onclick="setStep(5,this)">5</button>
        <button class="sm" onclick="setStep(10,this)">10</button>
        <button class="sm" onclick="setStep(20,this)">20</button>
      </span>
    </h2>
    <div style="background:#0b1120;border:1px solid var(--accent);border-radius:8px;padding:8px;margin-bottom:8px">
      <div class="row" style="justify-content:space-between;margin-bottom:4px">
        <b style="font-size:.82rem;color:var(--accent)">🎮 Lái 3 trục đồng thời (Bàn phím)</b>
        <label class="sub"><input type="checkbox" id="kbEn" checked> Bật</label>
      </div>
      <div class="sub" style="margin-bottom:6px">
        <b>A/D</b>: Xoay đế (J1) · <b>W/S</b>: Vươn vai (J2) · <b>Q/E</b> (hoặc ↑/↓): Khuỷu (J3) · <b>Shift</b>: Chậm (15°/s) · <b>Space</b>: E-Stop
      </div>
      <div class="row" style="margin-bottom:0;justify-content:space-between">
        <label class="sub">Tốc độ: <b id="kbSpdTxt">45°/s</b>
          <input type="range" id="kbSpd" min="15" max="85" step="5" value="45"
                 oninput="document.getElementById('kbSpdTxt').textContent=this.value+'°/s'">
        </label>
        <span id="kbStat" class="badge b-IDLE">READY</span>
      </div>
    </div>
    <div class="sub" style="margin-bottom:5px">Cartesian Jog (mm) — Dùng 0.5 / 1mm để căn tâm hốc chính xác:</div>
    <div class="jog-grid">
      <button onclick="jog('X',-1)">⬅ X -</button>
      <button class="btn-p" onclick="jog('Y',1)">⬆ Y + (Tiến)</button>
      <button onclick="jog('X',1)">X + ➡</button>
      <button class="btn-v" onclick="jog('Z',1)">🔼 Z + (Lên)</button>
      <button class="btn-p" onclick="jog('Y',-1)">⬇ Y - (Lùi)</button>
      <button class="btn-v" onclick="jog('Z',-1)">🔽 Z - (Xuống)</button>
    </div>
    <div class="sub" style="margin-bottom:5px">Joint Jog (°):</div>
    <div class="jog-grid">
      <button onclick="jog('J1',-1)">↺ J1 Base -</button>
      <button onclick="jog('J2',1)">⬆ J2 Shldr +</button>
      <button onclick="jog('J3',1)">⬆ J3 Elbow +</button>
      <button onclick="jog('J1',1)">↻ J1 Base +</button>
      <button onclick="jog('J2',-1)">⬇ J2 Shldr -</button>
      <button onclick="jog('J3',-1)">⬇ J3 Elbow -</button>
    </div>
    <div style="background:#0b1120;border:1px solid var(--green);border-radius:8px;padding:8px;margin-top:8px">
      <div class="row" style="justify-content:space-between;margin-bottom:6px">
        <b style="font-size:.82rem;color:var(--green)">🤏 Gripper Servo (Chân Z+ / GPIO 23)</b>
        <span class="sub">Hiện tại: <b id="gripCurTxt" style="color:#fff">115°</b></span>
      </div>
      <div class="row" style="margin-bottom:6px">
        <button class="btn-g" onclick="sendCmd('GRIP OPEN')">👐 Mở (O)</button>
        <button class="btn-w" onclick="sendCmd('GRIP CLOSE')">✊ Đóng (C)</button>
        <input type="range" id="gripRng" min="0" max="180" step="1" value="115" style="flex:1;min-width:110px"
               onpointerdown="gripDrag=true" onpointerup="gripDrag=false"
               oninput="document.getElementById('gripCurTxt').textContent=this.value+'°'"
               onchange="gripDrag=false;sendCmd('GRIP '+this.value)">
        <button class="sm btn-p" onclick="sendCmd('GRIP CAL OPEN '+gripRng.value)">Set Mở</button>
        <button class="sm btn-v" onclick="sendCmd('GRIP CAL CLOSE '+gripRng.value)">Set Đóng</button>
        <button class="sm" onclick="sendCmd('GRIP SAVE')">💾 Lưu</button>
      </div>
      <div class="sub">Góc Mở: <b id="gripOpenTxt">115°</b> · Góc Đóng: <b id="gripCloseTxt">35°</b> · Phím tắt: <b>O</b> Mở / <b>C</b> Đóng</div>
    </div>
    <div style="margin-top:12px">
      <div class="row" style="justify-content:space-between">
        <label for="wristRng"><b>Xoay kẹp quanh Z (X+)</b></label>
        <output id="wristTxt" for="wristRng">90°</output>
        <button id="wristCenter" class="sm btn-p" onclick="setWrist(90)">Về giữa 90°</button>
      </div>
      <div class="row sub">
        0°
        <input type="range" id="wristRng" min="0" max="180" step="1" value="90" style="flex:1;min-width:100px"
               oninput="wristTxt.value=this.value+'°'" onchange="setWrist(this.value)">
        180°
      </div>
    </div>
  </div>

  <!-- 3. REAL-TIME TELEMETRY & LIVE 2D VISUALIZER -->
  <div class="card">
    <h2>📡 Real-Time Pose &amp; Kinematics <span class="led"><span class="dot ok"></span>Live</span></h2>
    <div class="kpis">
      <div class="kpi"><div class="lbl">X (mm)</div><div class="val" id="vx">0.0</div></div>
      <div class="kpi"><div class="lbl">Y (mm)</div><div class="val" id="vy">174.0</div></div>
      <div class="kpi"><div class="lbl">Z (mm)</div><div class="val" id="vz">140.0</div></div>
      <div class="kpi"><div class="lbl">Queue</div><div class="val" id="vq">0</div></div>
      <div class="kpi"><div class="lbl">J1 Base</div><div class="val" id="vj1">0.0°</div></div>
      <div class="kpi"><div class="lbl">J2 Shldr</div><div class="val" id="vj2">90.0°</div></div>
      <div class="kpi"><div class="lbl">J3 Elbow</div><div class="val" id="vj3">0.0°</div></div>
      <div class="kpi"><div class="lbl">Homed</div><div class="val" id="vhomed">NO</div></div>
    </div>
    <div class="row" style="justify-content:space-between">
      <div>
        <span class="led"><span id="ex" class="dot"></span>End X</span>
        <span class="led"><span id="ey" class="dot"></span>End Y</span>
        <span class="led"><span id="ez" class="dot"></span>End Z</span>
      </div>
      <div class="sub">AP: <b>http://192.168.4.1</b></div>
    </div>
    <canvas id="viz" width="540" height="195"></canvas>
    <div class="row" style="margin-top:8px;justify-content:space-between;margin-bottom:0">
      <label class="sub">Profile:
        <select id="profSel" onchange="sendCmd('M205 S'+this.value)">
          <option value="3" selected>S-Curve Quintic (Min-Jerk)</option>
          <option value="2">Cosine Smooth</option>
          <option value="1">Trapezoidal</option>
          <option value="0">Flat</option>
        </select>
      </label>
      <label class="sub">Speed Override: <b id="ovrTxt">100%</b>
        <input type="range" id="ovrRng" min="20" max="200" step="10" value="100"
               oninput="document.getElementById('ovrTxt').textContent=this.value+'%'"
               onchange="sendCmd('M220 S'+this.value)">
      </label>
    </div>
  </div>

  <!-- 4. DIRECT G-CODE & CLASSIC TEACH CONSOLE -->
  <div class="card full">
    <h2>💻 Direct G-Code / Serial Console &amp; Quick Go</h2>
    <div class="row">
      <label class="sub">X:<input type="number" id="gx" value="0" step="5"></label>
      <label class="sub">Y:<input type="number" id="gy" value="174" step="5"></label>
      <label class="sub">Z:<input type="number" id="gz" value="140" step="5"></label>
      <label class="sub">F:<input type="number" id="gf" value="80" step="10"></label>
      <button class="btn-p" onclick="goXYZ()">▶ Go G0</button>
      <input type="text" id="rawCmd" placeholder="G0 X0 Y180 Z80 F80 | COMP LIST | M114" style="flex:1;min-width:200px"
             onkeydown="if(event.key==='Enter')sendRaw()">
      <button onclick="sendRaw()">Send</button>
    </div>
    <div id="log"></div>
  </div>
</div>

<script>
const OBJ_VI = ['1. Khối tròn','2. Lập phương','3. Lục giác','4. Tam giác','5. Quả trứng'];
let stepSize = 5;
let gripDrag = false;
const wristRng = document.getElementById('wristRng');
const wristTxt = document.getElementById('wristTxt');
function setWrist(angle){
  wristRng.value = angle;
  wristTxt.value = angle+'°';
  sendCmd('WRIST '+angle);
}

function logMsg(t){
  const el=document.getElementById('log');
  el.innerHTML += '<div>'+new Date().toLocaleTimeString()+' &gt; '+t+'</div>';
  el.scrollTop = el.scrollHeight;
}
function sendCmd(c){
  logMsg(c);
  return fetch('/api/cmd?c='+encodeURIComponent(c),{method:'POST'}).catch(e=>logMsg('ERR: '+e));
}
function setStep(v,btn){
  stepSize=v;
  btn.parentElement.querySelectorAll('button').forEach(b=>b.classList.remove('active'));
  btn.classList.add('active');
}
function jog(axis,dir){
  const d=(stepSize*dir).toFixed(1);
  sendCmd('JOG '+axis+' '+d);
}
function goXYZ(){
  sendCmd(`G0 X${gx.value} Y${gy.value} Z${gz.value} F${gf.value}`);
}
function sendRaw(){
  const i=document.getElementById('rawCmd');
  if(i.value.trim()){ sendCmd(i.value.trim()); i.value=''; }
}

function drawViz(j1Deg,j2Deg,j3Deg){
  const cv=document.getElementById('viz'), ctx=cv.getContext('2d');
  ctx.clearRect(0,0,cv.width,cv.height);
  const ox=115, oy=160, sc=0.62;
  ctx.strokeStyle='#1e293b'; ctx.lineWidth=1;
  ctx.beginPath(); ctx.moveTo(15,oy); ctx.lineTo(350,oy); ctx.moveTo(ox,15); ctx.lineTo(ox,180); ctx.stroke();
  const L1=140, L2=120, L3=54;
  const a2=j2Deg*Math.PI/180, a3=j3Deg*Math.PI/180;
  const r1=L1*Math.cos(a2), z1=L1*Math.sin(a2);
  const r2=r1+L2*Math.cos(a3), z2=z1+L2*Math.sin(a3);
  const r3=r2+L3, z3=z2;
  const px=r=>ox+r*sc, py=z=>oy-z*sc;
  ctx.lineWidth=5; ctx.lineCap='round';
  ctx.strokeStyle='#38bdf8'; ctx.beginPath(); ctx.moveTo(px(0),py(0)); ctx.lineTo(px(r1),py(z1)); ctx.stroke();
  ctx.strokeStyle='#a855f7'; ctx.beginPath(); ctx.moveTo(px(r1),py(z1)); ctx.lineTo(px(r2),py(z2)); ctx.stroke();
  ctx.strokeStyle='#22c55e'; ctx.beginPath(); ctx.moveTo(px(r2),py(z2)); ctx.lineTo(px(r3),py(z3)); ctx.stroke();
  [[0,0,'#f59e0b'],[r1,z1,'#e2e8f0'],[r2,z2,'#e2e8f0'],[r3,z3,'#22c55e']].forEach(p=>{
    ctx.fillStyle=p[2]; ctx.beginPath(); ctx.arc(px(p[0]),py(p[1]),4,0,Math.PI*2); ctx.fill();
  });
  ctx.fillStyle='#94a3b8'; ctx.font='11px sans-serif'; ctx.fillText('SIDE VIEW (R-Z)',12,16);

  const tx=450, ty=105, rad=68;
  ctx.strokeStyle='#334155'; ctx.lineWidth=1.5;
  ctx.beginPath(); ctx.arc(tx,ty,rad,0,Math.PI*2); ctx.stroke();
  const j1Rad = (j1Deg - 90)*Math.PI/180;
  ctx.strokeStyle='#38bdf8'; ctx.lineWidth=4;
  ctx.beginPath(); ctx.moveTo(tx,ty); ctx.lineTo(tx+Math.cos(j1Rad)*rad*0.85, ty+Math.sin(j1Rad)*rad*0.85); ctx.stroke();
  ctx.fillStyle='#f59e0b'; ctx.beginPath(); ctx.arc(tx,ty,5,0,Math.PI*2); ctx.fill();
  ctx.fillStyle='#94a3b8'; ctx.fillText('TOP VIEW (J1: '+j1Deg.toFixed(0)+'°)',388,16);
}

function refreshComp(){
  fetch('/api/comp').then(r=>r.json()).then(d=>{
    document.getElementById('zClr').value=d.zClr;
    document.getElementById('preL').value=d.preL;
    const tb=document.getElementById('compBody');
    tb.innerHTML='';
    d.slots.forEach((s,i)=>{
      const pTxt = s.pSet ? `${s.px.toFixed(0)},${s.py.toFixed(0)},${s.pz.toFixed(0)}` : 'Chưa đặt';
      const dTxt = s.dSet ? `${s.dx.toFixed(0)},${s.dy.toFixed(0)},${s.dz.toFixed(0)}` : 'Chưa đặt';
      tb.innerHTML += `<tr>
        <td><b>#${s.id}</b></td>
        <td style="text-align:left"><b>${OBJ_VI[i]||s.name}</b></td>
        <td><input type="checkbox" ${s.en?'checked':''} onchange="sendCmd('COMP EN ${s.id} '+(this.checked?1:0)).then(refreshComp)"></td>
        <td><button class="sm ${s.soft?'btn-v':''}" onclick="sendCmd('COMP SOFT ${s.id} ${s.soft?0:1}').then(refreshComp)">${s.soft?'SOFT':'FAST'}</button></td>
        <td>
          <span class="sub">${pTxt}</span>
          <button class="sm btn-p" onclick="sendCmd('COMP SET ${s.id} PICK').then(()=>setTimeout(refreshComp,150))">Set</button>
          <button class="sm" onclick="sendCmd('COMP GO ${s.id} PICK')">Go</button>
        </td>
        <td>
          <span class="sub">${dTxt}</span>
          <button class="sm btn-p" onclick="sendCmd('COMP SET ${s.id} PLACE').then(()=>setTimeout(refreshComp,150))">Set</button>
          <button class="sm" onclick="sendCmd('COMP GO ${s.id} PLACE')">Go</button>
        </td>
        <td><input type="number" min="0" max="180" value="${s.g}" style="width:52px"
             onchange="sendCmd('COMP GRIP ${s.id} '+this.value).then(refreshComp)"></td>
        <td>${s.ok?'<span class="ok-pill">PASS</span>':'<span class="no-pill">WAIT</span>'}</td>
        <td><button class="sm btn-g" onclick="sendCmd('COMP RUN ${s.id}')">▶ Test</button></td>
      </tr>`;
    });
  }).catch(()=>{});
}

// --- Real-Time 3-Axis Simultaneous Keyboard Teleop ---
const kbKeys = new Set();
let kbActive = false;
let teleopInFlight = false;

function computeTeleopVel(){
  const spd = (kbKeys.has('shift') ? 15 : parseFloat(document.getElementById('kbSpd').value));
  let v1 = 0, v2 = 0, v3 = 0;
  if(kbKeys.has('a')) v1 -= spd;
  if(kbKeys.has('d')) v1 += spd;
  if(kbKeys.has('w')) v2 -= spd; // Vai nghiêng tiến về trước
  if(kbKeys.has('s')) v2 += spd; // Vai ngả lùi về sau
  if(kbKeys.has('q') || kbKeys.has('arrowup'))   v3 += spd; // Khuỷu nâng lên
  if(kbKeys.has('e') || kbKeys.has('arrowdown')) v3 -= spd; // Khuỷu hạ xuống
  return {v1, v2, v3};
}

function sendTeleop(v1, v2, v3, isHeartbeat = false){
  if(isHeartbeat && teleopInFlight) return;
  const el = document.getElementById('kbStat');
  if(v1===0 && v2===0 && v3===0){
    el.textContent='READY'; el.className='badge b-IDLE';
  } else {
    el.textContent=`J1:${v1} J2:${v2} J3:${v3}`; el.className='badge b-AUTO_RUN';
  }
  teleopInFlight = true;
  fetch(`/api/teleop?v1=${v1}&v2=${v2}&v3=${v3}`, {method:'POST'})
    .catch(()=>{})
    .finally(()=>{ teleopInFlight = false; });
}

window.addEventListener('keydown', e => {
  const tag = document.activeElement.tagName;
  if(tag==='INPUT' || tag==='TEXTAREA' || tag==='SELECT') return;
  if(!document.getElementById('kbEn').checked) return;
  const k = e.key.toLowerCase();
  if(k === ' '){ e.preventDefault(); kbKeys.clear(); kbActive=false; sendTeleop(0,0,0,false); sendCmd('!'); return; }
  if(k === 'o'){ e.preventDefault(); sendCmd('GRIP OPEN'); return; }
  if(k === 'c'){ e.preventDefault(); sendCmd('GRIP CLOSE'); return; }
  if(['w','a','s','d','q','e','arrowup','arrowdown','shift'].includes(k)){
    e.preventDefault();
    if(!kbKeys.has(k)){
      kbKeys.add(k);
      const {v1,v2,v3} = computeTeleopVel();
      kbActive = (v1!==0 || v2!==0 || v3!==0);
      sendTeleop(v1,v2,v3,false);
    }
  }
});

window.addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if(kbKeys.delete(k)){
    const {v1,v2,v3} = computeTeleopVel();
    kbActive = (v1!==0 || v2!==0 || v3!==0);
    sendTeleop(v1,v2,v3,false);
  }
});

window.addEventListener('blur', () => {
  if(kbActive){ kbKeys.clear(); kbActive=false; sendTeleop(0,0,0,false); }
});

// Gửi nhịp giữ kết nối mỗi 180ms khi đang giữ phím (nuôi Watchdog 350ms trên ESP32)
setInterval(() => {
  if(kbActive){
    const {v1,v2,v3} = computeTeleopVel();
    sendTeleop(v1,v2,v3,true);
  }
}, 180);

// Chống dồn request HTTP & nhường 100% băng thông khi đang lái bàn phím
function schedulePoll(){
  if(kbActive){
    setTimeout(schedulePoll, 350);
    return;
  }
  const ctrl = new AbortController();
  const t = setTimeout(() => ctrl.abort(), 1500);
  fetch('/api/status', {signal: ctrl.signal})
    .then(r => r.json())
    .then(d => {
      vx.textContent=d.x.toFixed(1); vy.textContent=d.y.toFixed(1); vz.textContent=d.z.toFixed(1);
      vj1.textContent=d.j1.toFixed(1)+'°'; vj2.textContent=d.j2.toFixed(1)+'°'; vj3.textContent=d.j3.toFixed(1)+'°';
      vq.textContent=d.q;
      vhomed.textContent=d.homed?'YES':'NO';
      ex.className='dot '+(d.ex?'on':''); ey.className='dot '+(d.ey?'on':''); ez.className='dot '+(d.ez?'on':'');
      stBadge.textContent=d.st; stBadge.className='badge b-'+d.st;
      cState.textContent=d.cSt; cPhase.textContent=d.cPh;
      cProg.textContent=d.cDone+'/'+d.cTot;
      cTimer.textContent=(d.cMs/1000).toFixed(2)+' s';
      if(!gripDrag && d.gCur!==undefined){
        gripCurTxt.textContent=d.gCur+'°';
        gripRng.value=d.gCur;
      }
      if(d.gOpen!==undefined) gripOpenTxt.textContent=d.gOpen+'°';
      if(d.gClose!==undefined) gripCloseTxt.textContent=d.gClose+'°';
      if(!wristRng.matches(':active')){
        wristRng.disabled = d.wrist < 0 || d.st === 'ESTOP';
        document.getElementById('wristCenter').disabled = wristRng.disabled;
        if(d.wrist >= 0) wristRng.value = d.wrist;
        wristTxt.value = d.wrist >= 0 ? d.wrist+'°' : 'Lỗi PWM';
      }
      drawViz(d.j1,d.j2,d.j3);
    })
    .catch(() => {})
    .finally(() => {
      clearTimeout(t);
      setTimeout(schedulePoll, 350);
    });
}

schedulePoll();
refreshComp();
</script>
</body>
</html>
)rawliteral";

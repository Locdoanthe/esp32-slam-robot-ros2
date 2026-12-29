#include "web_portal.h"
#include "pins.h"
#include "config_store.h"
#include <WiFi.h>
#include <Wire.h>
#include <ESPmDNS.h>
#include <Update.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>SLAM Robot ESP32</title>
<style>
  *{box-sizing:border-box;font-family:system-ui,-apple-system,sans-serif}
  body{margin:0;padding:12px;background:#0b1220;color:#e2e8f0}
  h1{font-size:1.25rem;margin:0 0 10px;color:#38bdf8}
  h2{font-size:1rem;margin:0 0 10px;color:#7dd3fc;border-bottom:1px solid #1e293b;padding-bottom:6px}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:12px;max-width:1100px;margin:0 auto}
  .card{background:#111c33;border:1px solid #1e3a5f;border-radius:10px;padding:14px}
  .kv{display:grid;grid-template-columns:1fr 1fr;gap:6px;font-size:.9rem}
  .kv div{background:#0f172a;padding:6px 8px;border-radius:6px}
  .kv b{color:#38bdf8}
  .kv b.bad{color:#ef4444}
  label{display:block;font-size:.82rem;color:#94a3b8;margin-top:8px}
  input,select{width:100%;padding:8px;margin-top:3px;border-radius:6px;border:1px solid #334155;background:#0f172a;color:#f8fafc}
  .row{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .row3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px}
  button{margin-top:10px;padding:9px 14px;border:none;border-radius:6px;background:#0284c7;color:#fff;font-weight:600;cursor:pointer;width:100%}
  button:hover{background:#0369a1}
  .btn-warn{background:#b45309}.btn-warn:hover{background:#92400e}
  .btn-red{background:#b91c1c}.btn-red:hover{background:#991b1b}
  .btn-sm{padding:6px 10px;font-size:.82rem;margin-top:6px}
  .dpad{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;max-width:250px;margin:10px auto}
  .dpad button{margin:0;padding:16px 0;font-size:1.15rem;user-select:none;-webkit-user-select:none;touch-action:none}
  .dpad .empty{visibility:hidden}
  .dpad button.active{background:#0ea5e9;transform:scale(0.96)}
  .msg{padding:8px;border-radius:6px;margin-top:8px;font-size:.85rem;display:none}
  .ok{background:#064e3b;color:#a7f3d0;display:block}
  .err{background:#7f1d1d;color:#fecaca;display:block}
  .pill{display:inline-block;padding:2px 8px;border-radius:999px;font-size:.78rem;background:#1e293b}
</style>
</head>
<body>
<div style="max-width:1100px;margin:0 auto 10px;display:flex;justify-content:space-between;align-items:center;flex-wrap:wrap;gap:8px">
  <h1>SLAM Robot ESP32 — Control & Setup</h1>
  <span id="topBadge" class="pill">Loading...</span>
</div>

<div class="grid">
  <!-- LIVE STATUS -->
  <div class="card">
    <h2>Trạng thái tổng hợp (Live 2Hz)</h2>
    <div class="kv" id="liveBox">
      <div>Pin 3S: <b id="sBat">--</b></div>
      <div>Dòng/CS: <b id="sPwr">--</b></div>
      <div>Mode: <b id="sMode">--</b></div>
      <div>Agent: <b id="sAgent">--</b></div>
      <div>LiDAR: <b id="sLidar">--</b></div>
      <div>LiDAR RX: <b id="sLidarRx">--</b></div>
      <div>IMU: <b id="sImu">--</b></div>
      <div>Enc L/R: <b id="sEnc">--</b></div>
      <div>V / W: <b id="sVel">--</b></div>
      <div>Odom: <b id="sOdom">--</b></div>
      <div>RPM L/R: <b id="sRpm">--</b></div>
      <div>PWM L/R: <b id="sPwm">--</b></div>
      <div>Ticks L/R: <b id="sTicks">--</b></div>
      <div>SBUS: <b id="sSbus">--</b></div>
    </div>
    <div class="row3" style="margin-top:8px">
      <button class="btn-sm" onclick="act('mode',1)">PC AUTO</button>
      <button class="btn-sm" onclick="act('mode',2)">HYBRID</button>
      <button class="btn-sm" onclick="act('mode',3)">MANUAL</button>
    </div>
    <div class="row3">
      <button class="btn-sm btn-warn" onclick="act('lidar',1)">LiDAR ON</button>
      <button class="btn-sm btn-warn" onclick="act('lidar',0)">LiDAR OFF</button>
      <button class="btn-sm" onclick="act('reset_odom',1)">Reset Odom</button>
    </div>
    <div class="row">
      <button class="btn-sm" onclick="act('calib_imu',1)">Calib Gyro IMU</button>
      <button class="btn-sm" onclick="scanI2c()">Quét I2C (27/14)</button>
    </div>
    <div id="i2cOut" class="msg"></div>
  </div>

  <!-- SENSORS LIVE DETAIL & LIDAR RADAR -->
  <div class="card">
    <h2>Cảm biến chi tiết &amp; Radar LiDAR 2D</h2>
    <div class="kv">
      <div>Accel X/Y/Z (m/s²):<br><b id="sAcc">--</b></div>
      <div>Gyro X/Y/Z (rad/s):<br><b id="sGyro">--</b></div>
      <div style="grid-column:span 2">SBUS CH1..8:<br><b id="sCh">--</b></div>
    </div>
    <div style="text-align:center;margin-top:8px">
      <canvas id="radar" width="240" height="240" style="background:#070d18;border:1px solid #1e3a5f;border-radius:8px;max-width:100%"></canvas>
      <div style="font-size:.76rem;color:#94a3b8;margin-top:3px">Phạm vi hiển thị: bán kính 4.0 m (mũi tên = đầu xe +X)</div>
    </div>
  </div>

  <!-- WEB TELEOP CONTROL -->
  <div class="card">
    <h2>Điều khiển xe trên Web (PC / Điện thoại)</h2>
    <div style="font-size:.82rem;color:#94a3b8;margin-bottom:6px">
      Giữ nút hoặc dùng phím <b>W A S D</b> / <b>Mũi tên</b> (nhả ra là dừng, <b>Space</b> = phanh). Hoạt động ở mode <b>PC AUTO</b> &amp; <b>HYBRID</b>.
    </div>
    <div class="dpad">
      <div class="empty"></div>
      <button id="btnF" type="button" onpointerdown="startDrive(1,0,this)" onpointerup="stopDrive()" onpointerleave="stopDrive()" onpointercancel="stopDrive()">▲</button>
      <div class="empty"></div>
      <button id="btnL" type="button" onpointerdown="startDrive(0,1,this)" onpointerup="stopDrive()" onpointerleave="stopDrive()" onpointercancel="stopDrive()">◀</button>
      <button id="btnS" type="button" class="btn-red" onclick="stopDrive()">■</button>
      <button id="btnR" type="button" onpointerdown="startDrive(0,-1,this)" onpointerup="stopDrive()" onpointerleave="stopDrive()" onpointercancel="stopDrive()">▶</button>
      <div class="empty"></div>
      <button id="btnB" type="button" onpointerdown="startDrive(-1,0,this)" onpointerup="stopDrive()" onpointerleave="stopDrive()" onpointercancel="stopDrive()">▼</button>
      <div class="empty"></div>
    </div>
    <div class="row">
      <div>
        <label>Tốc độ thẳng: <b id="vLinLbl">0.20</b> m/s</label>
        <input id="vLin" type="range" min="0.05" max="0.36" step="0.01" value="0.20" oninput="document.getElementById('vLinLbl').textContent=parseFloat(this.value).toFixed(2)">
      </div>
      <div>
        <label>Tốc độ xoay: <b id="vAngLbl">1.20</b> rad/s</label>
        <input id="vAng" type="range" min="0.30" max="2.20" step="0.05" value="1.20" oninput="document.getElementById('vAngLbl').textContent=parseFloat(this.value).toFixed(2)">
      </div>
    </div>
    <div id="drvState" style="font-size:.82rem;color:#38bdf8;margin-top:6px;text-align:center">Đang dừng (0.00 m/s, 0.00 rad/s)</div>
  </div>

  <!-- WIFI & MICRO-ROS AGENT -->
  <div class="card">
    <h2>Wi-Fi & micro-ROS Agent</h2>
    <button type="button" class="btn-sm" onclick="scanWifi()">Quét Wi-Fi xung quanh</button>
    <select id="wifiList" style="display:none;margin-top:6px" onchange="if(this.value)document.getElementById('wifiSsid').value=this.value"></select>
    <form onsubmit="saveForm(event,'/api/save_wifi','msgWifi')">
      <label>Wi-Fi SSID (2.4 GHz)</label>
      <input id="wifiSsid" name="ssid" required>
      <label>Wi-Fi Password</label>
      <input id="wifiPass" name="pass" type="password" placeholder="Để trống nếu giữ mật khẩu cũ">
      <div class="row">
        <div><label>Ubuntu Agent IP</label><input id="agentIp" name="agentIp" required></div>
        <div><label>Agent Port</label><input id="agentPort" name="agentPort" type="number" required></div>
      </div>
      <button type="submit">Lưu Wi-Fi & Kết nối lại</button>
    </form>
    <div id="msgWifi" class="msg"></div>
  </div>

  <!-- MECHANICS & PID -->
  <div class="card">
    <h2>Cơ khí & PID (áp dụng ngay)</h2>
    <form onsubmit="saveForm(event,'/api/save_motion','msgMot')">
      <div class="row">
        <div><label>Ticks / vòng bánh</label><input id="ticksPerRev" name="tpr" type="number" step="0.1" required></div>
        <div><label>Max RPM bánh</label><input id="maxRpm" name="mrpm" type="number" step="0.5" required></div>
      </div>
      <div class="row">
        <div><label>Bán kính bánh R (m)</label><input id="wheelRadius" name="wrad" type="number" step="0.0001" required></div>
        <div><label>Khoảng cách 2 bánh L (m)</label><input id="wheelSeparation" name="wsep" type="number" step="0.0001" required></div>
      </div>
      <div class="row3">
        <div><label>Kp</label><input id="kp" name="kp" type="number" step="0.01" required></div>
        <div><label>Ki</label><input id="ki" name="ki" type="number" step="0.01" required></div>
        <div><label>Kd</label><input id="kd" name="kd" type="number" step="0.001" required></div>
      </div>
      <div class="row">
        <div><label>Đảo Motor Trái (1/-1)</label><select id="dirLeft" name="dirL"><option value="1">1</option><option value="-1">-1</option></select></div>
        <div><label>Đảo Motor Phải (1/-1)</label><select id="dirRight" name="dirR"><option value="1">1</option><option value="-1">-1</option></select></div>
      </div>
      <div class="row">
        <div><label>Đảo Encoder Trái (1/-1)</label><select id="encSignLeft" name="encL"><option value="1">1</option><option value="-1">-1</option></select></div>
        <div><label>Đảo Encoder Phải (1/-1)</label><select id="encSignRight" name="encR"><option value="1">1</option><option value="-1">-1</option></select></div>
      </div>
      <button type="submit">Lưu vào Flash</button>
    </form>
    <div id="msgMot" class="msg"></div>
  </div>

  <!-- SBUS & WEB OTA -->
  <div class="card">
    <h2>Tay cầm SBUS (GPIO16) & Nạp OTA</h2>
    <form onsubmit="saveForm(event,'/api/save_sbus','msgSbus')">
      <label>Kích hoạt SBUS</label>
      <select id="sbusEnabled" name="sbEn"><option value="0">Tắt (chưa gắn TX)</option><option value="1">Bật (đọc SBUS2 GPIO16)</option></select>
      <div class="row">
        <div><label>CH Tiến/Lùi (1..16)</label><input id="chThr" name="sbThr" type="number" min="1" max="16"></div>
        <div><label>CH Rẽ Trái/Phải</label><input id="chStr" name="sbStr" type="number" min="1" max="16"></div>
      </div>
      <div class="row">
        <div><label>CH Ga tốc độ TX</label><input id="chSpd" name="sbSpd" type="number" min="1" max="16"></div>
        <div><label>CH Công tắc Mode</label><input id="chMod" name="sbMod" type="number" min="1" max="16"></div>
      </div>
      <div class="row">
        <div><label>TX Max Linear (m/s)</label><input id="txLin" name="txLin" type="number" step="0.01"></div>
        <div><label>TX Max Angular (rad/s)</label><input id="txAng" name="txAng" type="number" step="0.05"></div>
      </div>
      <button type="submit">Lưu cấu hình SBUS</button>
    </form>
    <div id="msgSbus" class="msg"></div>

    <h2 style="margin-top:16px">Nạp Firmware Web OTA (.bin)</h2>
    <input type="file" id="otaFile" accept=".bin">
    <button type="button" class="btn-warn" onclick="uploadOta()">Nạp Firmware OTA</button>
    <div id="msgOta" class="msg"></div>
    <button type="button" class="btn-red btn-sm" onclick="if(confirm('Khởi động lại ESP32?'))act('reboot',1)">Khởi động lại ESP32</button>
  </div>
</div>

<script>
let formLoaded = false;
let otaInProgress = false;
async function pollStatus(){
  if(otaInProgress) return;
  try{
    const r = await fetch('/api/status');
    const d = await r.json();
    const setVal = (id, txt, bad) => {
      const el = document.getElementById(id);
      el.textContent = bad ? ('! ' + txt) : txt;
      el.className = bad ? 'bad' : '';
    };
    const pwrBad = (!d.inaOk || d.volt < 5.0 || d.batPct <= 15);
    const encBad = (!d.encL || !d.encR);
    const ldrBad = !d.lidarText.startsWith('OK');
    const imuBad = !d.imuText.startsWith('OK');
    const agtBad = !d.agentText.startsWith('OK');
    const sbusBad = !d.sbusOk;

    document.getElementById('topBadge').textContent = d.ap ? ('AP: SLAM_ROBOT_SETUP | 192.168.4.1') : ('IP: '+d.ip+' ('+d.rssi+' dBm)');
    setVal('sBat', d.inaOk ? ((d.volt < 5.0 ? 'NO 12V ('+d.volt.toFixed(2)+'V)' : d.batPct+'% ('+d.volt.toFixed(2)+'V)')) : 'NO INA219', pwrBad);
    setVal('sPwr', d.inaOk ? ((d.currMa/1000).toFixed(2)+'A / '+d.pwrW.toFixed(1)+'W') : '--.--A / --.-W', pwrBad);
    const mNames = {1:'PC AUTO',2:'HYBRID',3:'TX MANUAL'};
    setVal('sMode', mNames[d.mode] || d.mode, (d.mode===1 && agtBad) || (d.mode===3 && sbusBad));
    setVal('sAgent', d.agentText, agtBad);
    setVal('sLidar', d.lidarText, ldrBad);
    setVal('sLidarRx', ldrBad ? ('0 pts | '+d.lidarBytes+' B') : (d.lidarPts+' pts | '+d.lidarBytes+' B'), ldrBad);
    setVal('sImu', d.imuText, imuBad);
    setVal('sEnc', (d.encL?'L:OK':'!L:ERR')+' / '+(d.encR?'R:OK':'!R:ERR'), encBad);
    setVal('sVel', d.vx.toFixed(2)+'m/s | '+d.vyaw.toFixed(2)+'r/s', encBad || pwrBad);
    setVal('sOdom', d.ox.toFixed(2)+', '+d.oy.toFixed(2)+', '+d.oyaw.toFixed(0)+'°', encBad);
    setVal('sRpm', d.rpmL.toFixed(1)+' / '+d.rpmR.toFixed(1), encBad || pwrBad);
    setVal('sPwm', d.pwmL+' / '+d.pwmR, pwrBad);
    setVal('sTicks', d.ticksL+' / '+d.ticksR, encBad);
    setVal('sSbus', d.sbusOk ? ('OK GA:'+d.gaPct+'%') : 'NO RX (GA:---%)', sbusBad);
    setVal('sAcc', imuBad ? '--.-- | --.-- | --.--' : (d.ax.toFixed(2)+' | '+d.ay.toFixed(2)+' | '+d.az.toFixed(2)), imuBad);
    setVal('sGyro', imuBad ? '--.--- | --.--- | --.---' : (d.gx.toFixed(3)+' | '+d.gy.toFixed(3)+' | '+d.gz.toFixed(3)), imuBad);
    setVal('sCh', d.sbusOk ? d.ch.join(' | ') : 'NO RX SIGNAL', sbusBad);

    if(!formLoaded){
      formLoaded = true;
      document.getElementById('wifiSsid').value = d.cfg.ssid;
      document.getElementById('agentIp').value = d.cfg.agentIp;
      document.getElementById('agentPort').value = d.cfg.agentPort;
      document.getElementById('ticksPerRev').value = d.cfg.tpr;
      document.getElementById('maxRpm').value = d.cfg.mrpm;
      document.getElementById('wheelRadius').value = d.cfg.wrad;
      document.getElementById('wheelSeparation').value = d.cfg.wsep;
      document.getElementById('kp').value = d.cfg.kp;
      document.getElementById('ki').value = d.cfg.ki;
      document.getElementById('kd').value = d.cfg.kd;
      document.getElementById('dirLeft').value = d.cfg.dirL;
      document.getElementById('dirRight').value = d.cfg.dirR;
      document.getElementById('encSignLeft').value = d.cfg.encL;
      document.getElementById('encSignRight').value = d.cfg.encR;
      document.getElementById('sbusEnabled').value = d.cfg.sbEn;
      document.getElementById('chThr').value = d.cfg.sbThr + 1;
      document.getElementById('chStr').value = d.cfg.sbStr + 1;
      document.getElementById('chSpd').value = d.cfg.sbSpd + 1;
      document.getElementById('chMod').value = d.cfg.sbMod + 1;
      document.getElementById('txLin').value = d.cfg.txLin;
      document.getElementById('txAng').value = d.cfg.txAng;
    }
  }catch(e){}
}

async function scanWifi(){
  const sel = document.getElementById('wifiList');
  sel.style.display='block';
  sel.innerHTML='<option>Đang quét Wi-Fi...</option>';
  try{
    const r = await fetch('/api/scan_wifi');
    const list = await r.json();
    sel.innerHTML = '<option value="">-- Chọn mạng Wi-Fi 2.4GHz --</option>' +
      list.map(w => '<option value="'+w.ssid+'">'+w.ssid+' ('+w.rssi+' dBm)</option>').join('');
  }catch(e){ sel.innerHTML='<option>Lỗi quét Wi-Fi</option>'; }
}

async function saveForm(ev, url, msgId){
  ev.preventDefault();
  const box = document.getElementById(msgId);
  box.className = 'msg';
  const fd = new URLSearchParams(new FormData(ev.target));
  try{
    const r = await fetch(url, {method:'POST', body:fd});
    const txt = await r.text();
    box.textContent = txt;
    box.className = r.ok ? 'msg ok' : 'msg err';
  }catch(e){ box.textContent='Lỗi kết nối ESP32'; box.className='msg err'; }
}

async function act(name, val){
  const fd = new URLSearchParams();
  fd.append('cmd', name);
  fd.append('val', val);
  await fetch('/api/action', {method:'POST', body:fd});
  pollStatus();
}

let drvTimer = null;
let drvVx = 0, drvVyaw = 0;
let drvBtn = null;

function sendDrive(vx, vyaw){
  const fd = new URLSearchParams();
  fd.append('vx', vx.toFixed(3));
  fd.append('vyaw', vyaw.toFixed(3));
  fetch('/api/drive', {method:'POST', body:fd}).catch(()=>{});
  document.getElementById('drvState').textContent =
    (vx===0 && vyaw===0) ? 'Đang dừng (0.00 m/s, 0.00 rad/s)' :
    ('Đang chạy: vx=' + vx.toFixed(2) + ' m/s | w=' + vyaw.toFixed(2) + ' rad/s');
}

function startDrive(linDir, angDir, el){
  const vx = linDir * parseFloat(document.getElementById('vLin').value);
  const vyaw = angDir * parseFloat(document.getElementById('vAng').value);
  if(drvBtn && drvBtn !== el) drvBtn.classList.remove('active');
  drvBtn = el || null;
  if(drvBtn) drvBtn.classList.add('active');
  drvVx = vx; drvVyaw = vyaw;
  sendDrive(drvVx, drvVyaw);
  if(!drvTimer){
    drvTimer = setInterval(()=>sendDrive(drvVx, drvVyaw), 200);
  }
}

function stopDrive(){
  if(drvTimer){ clearInterval(drvTimer); drvTimer = null; }
  if(drvBtn){ drvBtn.classList.remove('active'); drvBtn = null; }
  if(drvVx !== 0 || drvVyaw !== 0){
    drvVx = 0; drvVyaw = 0;
    sendDrive(0, 0);
  }
}

const keyMap = {
  'w':[1,0,'btnF'], 'arrowup':[1,0,'btnF'],
  's':[-1,0,'btnB'], 'arrowdown':[-1,0,'btnB'],
  'a':[0,1,'btnL'], 'arrowleft':[0,1,'btnL'],
  'd':[0,-1,'btnR'], 'arrowright':[0,-1,'btnR']
};
let activeKey = null;
window.addEventListener('keydown', e => {
  if(['INPUT','SELECT','TEXTAREA'].includes(document.activeElement.tagName)) return;
  const k = e.key.toLowerCase();
  if(k === ' '){ e.preventDefault(); stopDrive(); return; }
  if(keyMap[k] && activeKey !== k){
    e.preventDefault();
    activeKey = k;
    const [l, a, id] = keyMap[k];
    startDrive(l, a, document.getElementById(id));
  }
});
window.addEventListener('keyup', e => {
  if(e.key.toLowerCase() === activeKey){ activeKey = null; stopDrive(); }
});
window.addEventListener('blur', () => { activeKey = null; stopDrive(); });

async function uploadOta(){
  const f = document.getElementById('otaFile').files[0];
  const box = document.getElementById('msgOta');
  if(!f){ box.textContent='Chưa chọn file firmware.bin!'; box.className='msg err'; return; }
  otaInProgress = true;
  stopDrive();
  box.textContent = 'Đang chuẩn bị chế độ OTA (dừng motor & micro-ROS)...';
  box.className = 'msg ok';
  try{
    const prep = new URLSearchParams();
    prep.append('cmd', 'prepare_ota');
    prep.append('val', '1');
    await fetch('/api/action', {method:'POST', body:prep});
    await new Promise(r => setTimeout(r, 350));
  }catch(e){}

  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/api/ota');
  xhr.upload.onprogress = e => {
    if(e.lengthComputable){
      const p = Math.round((e.loaded/e.total)*100);
      box.textContent = 'Đang nạp OTA: '+p+'% (đừng tắt nguồn)...';
      box.className = 'msg ok';
    }
  };
  xhr.onload = () => {
    box.textContent = xhr.responseText || 'Hoàn tất!';
    if(xhr.status === 200){
      box.className = 'msg ok';
      setTimeout(() => { otaInProgress = false; location.reload(); }, 5500);
    } else {
      box.className = 'msg err';
      otaInProgress = false;
    }
  };
  xhr.onerror = () => { box.textContent='Lỗi truyền OTA!'; box.className='msg err'; otaInProgress = false; };
  const fd = new FormData();
  fd.append('firmware', f, f.name);
  xhr.send(fd);
}

async function scanI2c(){
  const box = document.getElementById('i2cOut');
  box.textContent = 'Đang quét bus I2C (SDA=27, SCL=14)...';
  box.className = 'msg ok';
  try{
    const r = await fetch('/api/i2c_scan');
    box.textContent = await r.text();
  }catch(e){ box.textContent='Lỗi quét I2C'; box.className='msg err'; }
}

async function pollRadar(){
  if(otaInProgress) return;
  try{
    const r = await fetch('/api/lidar_mini');
    const pts = await r.json();
    const cv = document.getElementById('radar');
    const ctx = cv.getContext('2d');
    const w = cv.width, h = cv.height, cx = w/2, cy = h/2, R = w/2 - 8;
    ctx.clearRect(0,0,w,h);
    ctx.strokeStyle = '#1e3a5f'; ctx.lineWidth = 1;
    for(let k=1;k<=4;k++){ ctx.beginPath(); ctx.arc(cx,cy,R*k/4,0,Math.PI*2); ctx.stroke(); }
    ctx.beginPath(); ctx.moveTo(cx,4); ctx.lineTo(cx,h-4); ctx.moveTo(4,cy); ctx.lineTo(w-4,cy); ctx.stroke();
    // Mui ten dau xe (+X huong len tren)
    ctx.fillStyle = '#38bdf8';
    ctx.beginPath(); ctx.moveTo(cx,cy-10); ctx.lineTo(cx-5,cy+4); ctx.lineTo(cx+5,cy+4); ctx.closePath(); ctx.fill();
    // Ve 72 diem LiDAR (ban kinh 4.0m = 400cm)
    ctx.fillStyle = '#22c55e';
    for(let i=0;i<pts.length;i++){
      const cm = pts[i];
      if(cm > 0 && cm <= 400){
        const ang = (i * 5) * Math.PI / 180.0; // CCW tu +X
        const rr = (cm / 400.0) * R;
        const x = cx - Math.sin(ang) * rr; // +Y sang trai
        const y = cy - Math.cos(ang) * rr; // +X len tren
        ctx.fillRect(x-2, y-2, 4, 4);
      }
    }
  }catch(e){}
}

pollStatus();
pollRadar();
setInterval(pollStatus, 500);
setInterval(pollRadar, 600);
</script>
</body>
</html>
)rawliteral";

static String jsonEscape(const char* s) {
  String out;
  if (!s) return out;
  for (size_t i = 0; s[i] != '\0'; i++) {
    char c = s[i];
    if (c == '\"' || c == '\\') out += '\\';
    if ((uint8_t)c >= 0x20) out += c;
  }
  return out;
}

static const char* agentStateText(AgentState st) {
  switch (st) {
    case AGENT_CONNECTED:  return "OK (TX)";
    case AGENT_WAITING:    return "RETRYING";
    case AGENT_STANDBY:    return "STANDBY";
    case AGENT_OTA_PAUSED: return "OTA PAUSE";
    default:               return "OFFLINE";
  }
}

void WebPortal::begin() {
  WiFi.persistent(false);
  WiFi.setAutoReconnect(false);
  startStaConnect();
  setupRoutes();
  _server.begin();
}

void WebPortal::startStaConnect() {
  char ssid[64], pass[64];
  xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
  strlcpy(ssid, g_robot.cfg.wifiSsid, sizeof(ssid));
  strlcpy(pass, g_robot.cfg.wifiPass, sizeof(pass));
  xSemaphoreGive(g_robot.cfgMutex);

  if (strlen(ssid) == 0) {
    startCaptiveAp();
    return;
  }

  Serial.printf("[WIFI] Dang ket noi '%s'...\n", ssid);
  WiFi.mode(_apRunning ? WIFI_AP_STA : WIFI_STA);
  WiFi.begin(ssid, pass);
  WiFi.setSleep(false);
  _staConnecting = true;
  _staStartMs = millis();
  _lastStaRetryMs = millis();
}

void WebPortal::startCaptiveAp() {
  if (_apRunning) return;
  Serial.printf("[WIFI] Bat Captive Portal AP: %s (192.168.4.1)\n", AP_SETUP_SSID);
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SETUP_SSID);
  delay(100);
  _dns.setErrorReplyCode(DNSReplyCode::NoError);
  _dns.start(53, "*", WiFi.softAPIP());
  _apRunning = true;

  String apIp = WiFi.softAPIP().toString();
  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.apModeActive = true;
  strlcpy(g_robot.ipStr, apIp.c_str(), sizeof(g_robot.ipStr));
  portEXIT_CRITICAL(&g_robot.stateMux);
}

void WebPortal::stopCaptiveAp() {
  if (!_apRunning) return;
  _dns.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  _apRunning = false;

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.apModeActive = false;
  portEXIT_CRITICAL(&g_robot.stateMux);
}

bool WebPortal::consumeConfigNetworkChanged() {
  bool v = _netConfigChanged;
  _netConfigChanged = false;
  return v;
}

void WebPortal::setupRoutes() {
  _server.on("/", HTTP_GET, [this]() { handleRoot(); });
  _server.on("/api/status", HTTP_GET, [this]() { handleApiStatus(); });
  _server.on("/api/lidar_mini", HTTP_GET, [this]() { handleApiLidarMini(); });
  _server.on("/api/i2c_scan", HTTP_GET, [this]() { handleApiI2cScan(); });
  _server.on("/api/scan_wifi", HTTP_GET, [this]() { handleApiScanWifi(); });
  _server.on("/api/save_wifi", HTTP_POST, [this]() { handleSaveWifi(); });
  _server.on("/api/save_motion", HTTP_POST, [this]() { handleSaveMotion(); });
  _server.on("/api/save_sbus", HTTP_POST, [this]() { handleSaveSbus(); });
  _server.on("/api/action", HTTP_POST, [this]() { handleQuickAction(); });
  _server.on("/api/drive", HTTP_POST, [this]() { handleDrive(); });
  _server.on("/api/ota", HTTP_POST,
             [this]() { handleOtaFinish(); },
             [this]() { handleOtaUpload(); });

  // Captive portal probe URLs cho Android, iOS, Windows, Linux
  _server.on("/generate_204", HTTP_GET, [this]() { handleCaptiveRedirect(); });
  _server.on("/gen_204", HTTP_GET, [this]() { handleCaptiveRedirect(); });
  _server.on("/hotspot-detect.html", HTTP_GET, [this]() { handleCaptiveRedirect(); });
  _server.on("/library/test/success.html", HTTP_GET, [this]() { handleCaptiveRedirect(); });
  _server.on("/ncsi.txt", HTTP_GET, [this]() { handleCaptiveRedirect(); });
  _server.on("/connecttest.txt", HTTP_GET, [this]() { handleCaptiveRedirect(); });
  _server.on("/fwlink", HTTP_GET, [this]() { handleCaptiveRedirect(); });
  _server.onNotFound([this]() { handleCaptiveRedirect(); });
}

void WebPortal::handleCaptiveRedirect() {
  if (_apRunning) {
    _server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
    _server.send(302, "text/plain", "");
  } else {
    handleRoot();
  }
}

void WebPortal::handleRoot() {
  _server.send_P(200, "text/html", INDEX_HTML);
}

void WebPortal::handleApiStatus() {
  RobotConfig cfg;
  xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
  cfg = g_robot.cfg;
  xSemaphoreGive(g_robot.cfgMutex);

  PowerData pwr;
  OdomData odom;
  ImuData imu;
  MotorTelemetry mot;
  SbusState sbus;
  int64_t ticksL, ticksR;
  LidarHealth lidarH;
  float lidarHz;
  int lidarPts;
  uint32_t lidarBytes;
  AgentState agentSt;
  bool apAct;
  int8_t rssi;
  char ipBuf[24];
  uint8_t mode = g_robot.controlMode;

  portENTER_CRITICAL(&g_robot.stateMux);
  pwr = g_robot.power;
  odom = g_robot.odom;
  imu = g_robot.imu;
  mot = g_robot.motor;
  sbus = g_robot.sbus;
  ticksL = g_robot.rawTicksL;
  ticksR = g_robot.rawTicksR;
  lidarH = g_robot.lidarHealth;
  lidarHz = g_robot.lidarHz;
  lidarPts = g_robot.lidarValidPts;
  lidarBytes = g_robot.lidarRxBytes;
  agentSt = g_robot.agentState;
  apAct = g_robot.apModeActive;
  rssi = g_robot.wifiRssi;
  strlcpy(ipBuf, g_robot.ipStr, sizeof(ipBuf));
  portEXIT_CRITICAL(&g_robot.stateMux);

  char lidarTxt[24];
  if (lidarH == LIDAR_OK) snprintf(lidarTxt, sizeof(lidarTxt), "OK %.1fHz", lidarHz);
  else if (lidarH == LIDAR_OFF) strlcpy(lidarTxt, "OFF", sizeof(lidarTxt));
  else if (lidarH == LIDAR_BAD_DATA) strlcpy(lidarTxt, "BAD DATA", sizeof(lidarTxt));
  else strlcpy(lidarTxt, "NO SIGNAL", sizeof(lidarTxt));

  char imuTxt[32];
  if (imu.health == IMU_OK) snprintf(imuTxt, sizeof(imuTxt), "OK %.0fHz (0x%02X)", imu.hz, imu.whoAmI);
  else if (imu.health == IMU_CALIBRATING) strlcpy(imuTxt, "CALIB", sizeof(imuTxt));
  else strlcpy(imuTxt, "I2C ERR", sizeof(imuTxt));

  String j;
  j.reserve(1300);
  j += "{";
  j += "\"ap\":" + String(apAct ? "true" : "false");
  j += ",\"ip\":\"" + String(ipBuf) + "\"";
  j += ",\"rssi\":" + String((int)rssi);
  j += ",\"mode\":" + String((int)mode);
  j += ",\"inaOk\":" + String(pwr.inaOk ? "true" : "false");
  j += ",\"batPct\":" + String(pwr.batteryPct);
  j += ",\"volt\":" + String(pwr.voltageV, 2);
  j += ",\"currMa\":" + String(pwr.currentMa, 1);
  j += ",\"pwrW\":" + String(pwr.powerW, 2);
  j += ",\"agentText\":\"" + String(agentStateText(agentSt)) + "\"";
  j += ",\"lidarText\":\"" + String(lidarTxt) + "\"";
  j += ",\"lidarPts\":" + String(lidarPts);
  j += ",\"lidarBytes\":" + String(lidarBytes);
  j += ",\"imuText\":\"" + String(imuTxt) + "\"";
  j += ",\"ax\":" + String(imu.ax, 2);
  j += ",\"ay\":" + String(imu.ay, 2);
  j += ",\"az\":" + String(imu.az, 2);
  j += ",\"gx\":" + String(imu.gx, 3);
  j += ",\"gy\":" + String(imu.gy, 3);
  j += ",\"gz\":" + String(imu.gz, 3);
  j += ",\"encL\":" + String(mot.encLeftOk ? "true" : "false");
  j += ",\"encR\":" + String(mot.encRightOk ? "true" : "false");
  j += ",\"vx\":" + String(odom.vx, 2);
  j += ",\"vyaw\":" + String(odom.vyaw, 2);
  j += ",\"ox\":" + String(odom.x, 3);
  j += ",\"oy\":" + String(odom.y, 3);
  j += ",\"oyaw\":" + String(odom.theta * 180.0 / M_PI, 1);
  j += ",\"rpmL\":" + String(mot.rpmL, 1);
  j += ",\"rpmR\":" + String(mot.rpmR, 1);
  j += ",\"pwmL\":" + String(mot.pwmL);
  j += ",\"pwmR\":" + String(mot.pwmR);
  j += ",\"ticksL\":" + String((long)ticksL);
  j += ",\"ticksR\":" + String((long)ticksR);
  j += ",\"sbusOk\":" + String((sbus.connected && !sbus.failsafe) ? "true" : "false");
  j += ",\"gaPct\":" + String((int)sbus.speedScalePct);
  j += ",\"ch\":[";
  for (int i = 0; i < 8; i++) {
    if (i > 0) j += ",";
    j += String(sbus.channels[i]);
  }
  j += "]";
  j += ",\"cfg\":{";
  j += "\"ssid\":\"" + jsonEscape(cfg.wifiSsid) + "\"";
  j += ",\"agentIp\":\"" + jsonEscape(cfg.agentIp) + "\"";
  j += ",\"agentPort\":" + String(cfg.agentPort);
  j += ",\"tpr\":" + String(cfg.ticksPerRev, 1);
  j += ",\"mrpm\":" + String(cfg.maxRpm, 1);
  j += ",\"wrad\":" + String(cfg.wheelRadius, 4);
  j += ",\"wsep\":" + String(cfg.wheelSeparation, 4);
  j += ",\"kp\":" + String(cfg.kp, 3);
  j += ",\"ki\":" + String(cfg.ki, 3);
  j += ",\"kd\":" + String(cfg.kd, 4);
  j += ",\"dirL\":" + String((int)cfg.dirLeft);
  j += ",\"dirR\":" + String((int)cfg.dirRight);
  j += ",\"encL\":" + String((int)cfg.encSignLeft);
  j += ",\"encR\":" + String((int)cfg.encSignRight);
  j += ",\"sbEn\":" + String((int)cfg.sbusEnabled);
  j += ",\"sbThr\":" + String((int)cfg.sbusChThrottle);
  j += ",\"sbStr\":" + String((int)cfg.sbusChSteer);
  j += ",\"sbSpd\":" + String((int)cfg.sbusChSpeed);
  j += ",\"sbMod\":" + String((int)cfg.sbusChMode);
  j += ",\"txLin\":" + String(cfg.txMaxLinVel, 2);
  j += ",\"txAng\":" + String(cfg.txMaxAngVel, 2);
  j += "}}";

  _server.send(200, "application/json", j);
}

void WebPortal::handleApiLidarMini() {
  uint16_t mini[72];
  portENTER_CRITICAL(&g_robot.stateMux);
  memcpy(mini, g_robot.lidarMiniCm, sizeof(mini));
  portEXIT_CRITICAL(&g_robot.stateMux);

  String out;
  out.reserve(320);
  out += "[";
  for (int i = 0; i < 72; i++) {
    if (i > 0) out += ",";
    out += String(mini[i]);
  }
  out += "]";
  _server.send(200, "application/json", out);
}

void WebPortal::handleApiI2cScan() {
  String found = "I2C (SDA=27, SCL=14): ";
  int cnt = 0;
  if (xSemaphoreTake(g_robot.i2cMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
    for (uint8_t addr = 0x03; addr < 0x78; addr++) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        if (cnt > 0) found += ", ";
        char buf[24];
        const char* tag = "";
        if (addr == 0x40) tag = " (INA219)";
        else if (addr == 0x68 || addr == 0x69) tag = " (MPU)";
        snprintf(buf, sizeof(buf), "0x%02X%s", addr, tag);
        found += buf;
        cnt++;
      }
    }
    xSemaphoreGive(g_robot.i2cMutex);
  } else {
    found += "I2C BUSY";
  }
  if (cnt == 0) found += "Khong tim thay thiet bi nao!";
  _server.send(200, "text/plain", found);
}

void WebPortal::handleApiScanWifi() {
  int n = WiFi.scanNetworks();
  String out = "[";
  for (int i = 0; i < n; i++) {
    if (i > 0) out += ",";
    String s = WiFi.SSID(i);
    s.replace("\"", "");
    out += "{\"ssid\":\"" + s + "\",\"rssi\":" + String(WiFi.RSSI(i)) + "}";
  }
  out += "]";
  WiFi.scanDelete();
  _server.send(200, "application/json", out);
}

void WebPortal::handleSaveWifi() {
  String ssid = _server.arg("ssid");
  String pass = _server.arg("pass");
  String ip   = _server.arg("agentIp");
  int port    = _server.arg("agentPort").toInt();

  ssid.trim();
  ip.trim();
  if (ssid.length() == 0 || ip.length() == 0 || port <= 0 || port > 65535) {
    _server.send(400, "text/plain", "Du lieu Wi-Fi / Agent IP khong hop le!");
    return;
  }

  xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
  bool wifiChanged = (ssid != String(g_robot.cfg.wifiSsid)) || (pass.length() > 0);
  strlcpy(g_robot.cfg.wifiSsid, ssid.c_str(), sizeof(g_robot.cfg.wifiSsid));
  if (pass.length() > 0) {
    strlcpy(g_robot.cfg.wifiPass, pass.c_str(), sizeof(g_robot.cfg.wifiPass));
  }
  strlcpy(g_robot.cfg.agentIp, ip.c_str(), sizeof(g_robot.cfg.agentIp));
  g_robot.cfg.agentPort = (uint16_t)port;
  ConfigStore::save(g_robot.cfg);
  xSemaphoreGive(g_robot.cfgMutex);

  _netConfigChanged = true;
  if (wifiChanged) {
    _server.send(200, "text/plain", "Da luu! ESP32 se ket noi Wi-Fi moi sau 1 giay...");
    _rebootPending = true;
    _rebootAtMs = millis() + 1200;
  } else {
    _server.send(200, "text/plain", "Da luu IP/Port micro-ROS Agent! Dang ket noi lai Agent...");
  }
}

void WebPortal::handleSaveMotion() {
  xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
  if (_server.hasArg("tpr"))  g_robot.cfg.ticksPerRev     = max(100.0f, _server.arg("tpr").toFloat());
  if (_server.hasArg("mrpm")) g_robot.cfg.maxRpm          = max(10.0f,  _server.arg("mrpm").toFloat());
  if (_server.hasArg("wrad")) g_robot.cfg.wheelRadius     = max(0.005f, _server.arg("wrad").toFloat());
  if (_server.hasArg("wsep")) g_robot.cfg.wheelSeparation = max(0.05f,  _server.arg("wsep").toFloat());
  if (_server.hasArg("kp"))   g_robot.cfg.kp              = max(0.0f,   _server.arg("kp").toFloat());
  if (_server.hasArg("ki"))   g_robot.cfg.ki              = max(0.0f,   _server.arg("ki").toFloat());
  if (_server.hasArg("kd"))   g_robot.cfg.kd              = max(0.0f,   _server.arg("kd").toFloat());
  if (_server.hasArg("dirL")) g_robot.cfg.dirLeft         = (_server.arg("dirL").toInt() < 0) ? -1 : 1;
  if (_server.hasArg("dirR")) g_robot.cfg.dirRight        = (_server.arg("dirR").toInt() < 0) ? -1 : 1;
  if (_server.hasArg("encL")) g_robot.cfg.encSignLeft     = (_server.arg("encL").toInt() < 0) ? -1 : 1;
  if (_server.hasArg("encR")) g_robot.cfg.encSignRight    = (_server.arg("encR").toInt() < 0) ? -1 : 1;
  ConfigStore::save(g_robot.cfg);
  xSemaphoreGive(g_robot.cfgMutex);

  _server.send(200, "text/plain", "Da luu thong so Co khi & PID vao Flash va ap dung ngay!");
}

void WebPortal::handleSaveSbus() {
  xSemaphoreTake(g_robot.cfgMutex, portMAX_DELAY);
  if (_server.hasArg("sbEn"))  g_robot.cfg.sbusEnabled    = (_server.arg("sbEn").toInt() != 0) ? 1 : 0;
  if (_server.hasArg("sbThr")) g_robot.cfg.sbusChThrottle = constrain(_server.arg("sbThr").toInt() - 1, 0, 15);
  if (_server.hasArg("sbStr")) g_robot.cfg.sbusChSteer    = constrain(_server.arg("sbStr").toInt() - 1, 0, 15);
  if (_server.hasArg("sbSpd")) g_robot.cfg.sbusChSpeed    = constrain(_server.arg("sbSpd").toInt() - 1, 0, 15);
  if (_server.hasArg("sbMod")) g_robot.cfg.sbusChMode     = constrain(_server.arg("sbMod").toInt() - 1, 0, 15);
  if (_server.hasArg("txLin")) g_robot.cfg.txMaxLinVel    = constrain(_server.arg("txLin").toFloat(), 0.05f, 1.0f);
  if (_server.hasArg("txAng")) g_robot.cfg.txMaxAngVel    = constrain(_server.arg("txAng").toFloat(), 0.2f, 5.0f);
  ConfigStore::save(g_robot.cfg);
  xSemaphoreGive(g_robot.cfgMutex);

  _server.send(200, "text/plain", "Da luu cau hinh SBUS vao Flash!");
}

void WebPortal::handleQuickAction() {
  String cmd = _server.arg("cmd");
  int val = _server.arg("val").toInt();

  if (cmd == "mode" && val >= 1 && val <= 3) {
    g_robot.controlMode = (uint8_t)val;
  } else if (cmd == "lidar") {
    g_robot.lidarEnabled = (val != 0);
  } else if (cmd == "reset_odom") {
    g_robot.resetOdomReq = true;
  } else if (cmd == "calib_imu") {
    g_robot.calibImuReq = true;
  } else if (cmd == "prepare_ota") {
    g_robot.otaModeActive = (val != 0);
  } else if (cmd == "reboot") {
    _rebootPending = true;
    _rebootAtMs = millis() + 500;
  }
  _server.send(200, "text/plain", "OK");
}

void WebPortal::handleDrive() {
  float vx = _server.hasArg("vx") ? _server.arg("vx").toFloat() : 0.0f;
  float vyaw = _server.hasArg("vyaw") ? _server.arg("vyaw").toFloat() : 0.0f;
  vx = constrain(vx, -0.40f, 0.40f);
  vyaw = constrain(vyaw, -3.0f, 3.0f);
  uint32_t now = millis();

  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.cmdVelVx = vx;
  g_robot.cmdVelVyaw = vyaw;
  g_robot.lastCmdVelMs = now;
  g_robot.lastWebDriveMs = (fabsf(vx) > 0.001f || fabsf(vyaw) > 0.001f) ? now : 0;
  portEXIT_CRITICAL(&g_robot.stateMux);

  _server.send(200, "text/plain", "OK");
}

void WebPortal::handleOtaUpload() {
  HTTPUpload& upload = _server.upload();
  if (upload.status == UPLOAD_FILE_START) {
    // Tam dung micro-ROS, ngat ngay motor LiDAR (tranh ngat UART2 khi ghi Flash) & phanh motor
    g_robot.otaModeActive = true;
    digitalWrite(PIN_LIDAR_PWM, LOW);
    digitalWrite(PIN_LIDAR_EN, LOW);
    Serial.printf("[OTA] Bat dau nap: %s\n", upload.filename.c_str());
    if (!Update.begin(UPDATE_SIZE_UNKNOWN)) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_WRITE) {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_END) {
    if (Update.end(true)) {
      Serial.printf("[OTA] Thanh cong: %u bytes\n", upload.totalSize);
    } else {
      Update.printError(Serial);
    }
  } else if (upload.status == UPLOAD_FILE_ABORTED) {
    Update.abort();
    g_robot.otaModeActive = false;
    Serial.println("[OTA] Da huy nap OTA");
  }
}

void WebPortal::handleOtaFinish() {
  if (Update.hasError()) {
    g_robot.otaModeActive = false;
    _server.send(500, "text/plain", "Nap OTA that bai! Kiem tra lai file .bin.");
  } else {
    _server.send(200, "text/plain", "Nap OTA thanh cong! ESP32 dang khoi dong lai...");
    _rebootPending = true;
    _rebootAtMs = millis() + 1000;
  }
}

void WebPortal::loop() {
  if (_apRunning) {
    _dns.processNextRequest();
  }
  _server.handleClient();

  uint32_t now = millis();
  if (_rebootPending && now >= _rebootAtMs) {
    ESP.restart();
  }

  // Kiem tra trang thai Wi-Fi moi 500ms
  if (now - _lastNetCheckMs < 500) return;
  _lastNetCheckMs = now;

  bool connected = (WiFi.status() == WL_CONNECTED);

  if (connected) {
    _staConnecting = false;
    if (_apRunning) {
      stopCaptiveAp();
    }
    if (!_mdnsStarted) {
      if (MDNS.begin(MDNS_HOSTNAME)) {
        MDNS.addService("http", "tcp", 80);
        _mdnsStarted = true;
        Serial.printf("[WIFI] Da ket noi! IP: %s | http://%s.local\n",
                      WiFi.localIP().toString().c_str(), MDNS_HOSTNAME);
      }
    }
    int8_t rssi = (int8_t)WiFi.RSSI();
    String staIp = WiFi.localIP().toString();
    portENTER_CRITICAL(&g_robot.stateMux);
    g_robot.wifiConnected = true;
    g_robot.wifiRssi = rssi;
    strlcpy(g_robot.ipStr, staIp.c_str(), sizeof(g_robot.ipStr));
    portEXIT_CRITICAL(&g_robot.stateMux);
    return;
  }

  // Chua co Wi-Fi STA
  portENTER_CRITICAL(&g_robot.stateMux);
  g_robot.wifiConnected = false;
  g_robot.wifiRssi = 0;
  if (!_apRunning) {
    strlcpy(g_robot.ipStr, "CONNECTING...", sizeof(g_robot.ipStr));
  }
  portEXIT_CRITICAL(&g_robot.stateMux);

  // Neu dang o TX MANUAL va bi mat mang -> KHONG tu dong ket noi lai (theo SPEC)
  if (g_robot.controlMode == MODE_TX_MANUAL && !_apRunning) {
    _staConnecting = false;
    return;
  }

  // Lan dau khoi dong cho 15s -> khong duoc thi tu bat AP Captive Portal
  if (_staConnecting && (now - _staStartMs >= WIFI_CONNECT_TIMEOUT_MS)) {
    _staConnecting = false;
    startCaptiveAp();
    return;
  }

  // O AUTO / HYBRID: dinh ky 10s thu ket noi lai Wi-Fi nen (ke ca khi dang bat AP)
  if (!_staConnecting && (now - _lastStaRetryMs >= 10000)) {
    startStaConnect();
  }
}

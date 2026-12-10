"use strict";
const SERVICE_UUID='7b2e0001-8f4a-4b8d-a2b7-2d7c6e5f0001';
const DATA_UUID='7b2e0002-8f4a-4b8d-a2b7-2d7c6e5f0001';
let device=null, characteristic=null, enabled=false, speed=160, activeMove=null, heartbeat=null;
const $=id=>document.getElementById(id);
const enc=new TextEncoder();
function status(on){$('connectionBadge').textContent=on?'● CONNECTED':'● DISCONNECTED';$('linkStatus').textContent=on?'Online':'Offline';$('robotState').textContent=on?'BLE LINK ACTIVE':'STANDBY';$('connectBtn').textContent=on?'Disconnect':'Connect ESP32';$('startBtn').disabled=!on;$('stopBtn').disabled=!on;}
function error(t){$('errorMessage').textContent=t||'';}
async function send(obj){if(!characteristic||!device?.gatt?.connected){error('Connect ESP32 first.');return false;}try{await characteristic.writeValue(enc.encode(JSON.stringify(obj)+'\n'));error('');return true;}catch(e){error('Command failed: '+e.message);return false;}}
async function connect(){if(!navigator.bluetooth){error('Web Bluetooth unavailable. Open this HTTPS page in Chrome Android.');return;}try{ $('connectBtn').disabled=true;device=await navigator.bluetooth.requestDevice({filters:[{name:'PROJECT_BUJJI'}],optionalServices:[SERVICE_UUID]});device.addEventListener('gattserverdisconnected',disconnected);const server=await device.gatt.connect();const service=await server.getPrimaryService(SERVICE_UUID);characteristic=await service.getCharacteristic(DATA_UUID);await characteristic.startNotifications();characteristic.addEventListener('characteristicvaluechanged',telemetry);status(true);await send({cmd:'STOP'});await send({cmd:'SERVO',angle:90});}catch(e){error('Bluetooth connection: '+e.message);status(false);}finally{$('connectBtn').disabled=false;}}
function disconnected(){characteristic=null;enabled=false;stopHeartbeat();status(false);error('BLE disconnected. Robot firmware should stop motors.');}
function stopHeartbeat(){if(heartbeat){clearInterval(heartbeat);heartbeat=null;}}
async function disconnect(){if(device?.gatt?.connected)device.gatt.disconnect();disconnected();}
function telemetry(ev){try{const d=JSON.parse(new TextDecoder().decode(ev.target.value));if(Number.isFinite(d.distance)){$('distance').textContent=d.distance<0?'--':Math.round(d.distance);$('bigDistance').textContent=d.distance<0?'--':Math.round(d.distance);$('distanceBar').style.width=Math.max(0,Math.min(100,d.distance/150*100))+'%';$('obstacleState').textContent=d.obstacle?'OBSTACLE':'PATH CLEAR';$('safetyText').textContent=d.obstacle?'Forward movement blocked.':'No obstacle inside stop threshold.';}if(Number.isFinite(d.angle))servoUI(d.angle,false);if(Number.isFinite(d.meters))$('travelled').textContent=d.meters.toFixed(2);if(Number.isFinite(d.pulses))$('pulses').textContent=d.pulses;if(d.lat&&d.lon){$('latitude').textContent=d.lat.toFixed(6);$('longitude').textContent=d.lon.toFixed(6);$('gpsCoords').textContent=d.lat.toFixed(5)+', '+d.lon.toFixed(5);$('gpsStatus').textContent='Fix available';$('mapLink').href='https://maps.google.com/?q='+d.lat+','+d.lon;$('mapLink').classList.remove('disabled');}else $('gpsStatus').textContent='No fix yet';$('satellites').textContent=d.sats??'--';$('gpsAge').textContent=d.gpsAge<60000?Math.round(d.gpsAge/1000)+' s':'--';$('mode').textContent=d.mode||'--';$('lastUpdate').textContent=new Date().toLocaleTimeString();}catch(_){}}
function servoUI(a,transmit=true){a=Math.max(0,Math.min(180,Math.round(a)));$('servoRange').value=a;$('servoValue').textContent=a+'°';$('needle').style.transform='rotate('+(a-90)+'deg)';document.querySelectorAll('[data-angle]').forEach(b=>b.classList.toggle('active',Number(b.dataset.angle)===a));if(transmit)send({cmd:'SERVO',angle:a});}
async function start(){if(await send({cmd:'START'})){enabled=true;$('driveMessage').textContent='Drive enabled. Press and hold a direction.';}}
async function stop(){enabled=false;activeMove=null;stopHeartbeat();await send({cmd:'STOP'});$('driveMessage').textContent='STOP command sent.';}
async function move(dir){if(dir==='STOP'){stop();return;}if(!enabled){$('driveMessage').textContent='Tap START MOTORS first.';return;}activeMove=dir;await send({cmd:'MOVE',dir,speed});stopHeartbeat();heartbeat=setInterval(()=>{if(activeMove&&enabled)send({cmd:'MOVE',dir:activeMove,speed});},500);}
function release(){if(activeMove){activeMove=null;stopHeartbeat();send({cmd:'STOP'});}}
$('connectBtn').onclick=()=>device?.gatt?.connected?disconnect():connect();
$('startBtn').onclick=start;$('stopBtn').onclick=stop;
$('speedRange').oninput=e=>{$('speedValue').textContent=e.target.value;speed=Number(e.target.value);};
$('speedRange').onchange=()=>send({cmd:'SPEED',speed});
$('servoRange').oninput=e=>servoUI(Number(e.target.value),false);$('servoRange').onchange=()=>send({cmd:'SERVO',angle:Number($('servoRange').value)});
document.querySelectorAll('[data-angle]').forEach(b=>b.onclick=()=>servoUI(Number(b.dataset.angle)));
document.querySelectorAll('[data-move]').forEach(b=>{const dir=b.dataset.move;b.addEventListener('pointerdown',e=>{e.preventDefault();move(dir);});['pointerup','pointercancel','pointerleave'].forEach(ev=>b.addEventListener(ev,release));});
status(false);
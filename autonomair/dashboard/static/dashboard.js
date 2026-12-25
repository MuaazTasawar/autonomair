'use strict';

const STALE_AFTER_MS = 3000;
const LINK_LOST_AFTER_S = 5;
const TOKEN_KEY = 'autonomair-token';
const GPS_FIX = ['No GPS', 'No fix', '2D', '3D', 'DGPS', 'RTK float', 'RTK fixed'];

const $ = (id) => document.getElementById(id);

function setText(id, value, suffix = '') {
  $(id).textContent = value === null || value === undefined ? '—' : value + suffix;
}

function setNumber(id, value, digits, suffix = '') {
  setText(id, value === null || value === undefined ? null : value.toFixed(digits), suffix);
}

function addLog(message, type = 'info') {
  const entry = document.createElement('div');
  entry.className = `log-entry ${type}`;
  entry.textContent = `[${new Date().toLocaleTimeString()}] ${message}`;
  $('log').prepend(entry);
  if ($('log').children.length > 50) $('log').lastChild.remove();
}

// ---- Map ----------------------------------------------------------------- //

const map = L.map('map').setView([0, 0], 2);
L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', {
  maxZoom: 19,
  attribution: '© OpenStreetMap contributors',
}).addTo(map);
const path = L.polyline([], { color: '#58a6ff', weight: 2, opacity: 0.6 }).addTo(map);
const points = [];
let marker = null;

function updateMap(lat, lon) {
  if (lat === null || lon === null) return;
  const position = [lat, lon];
  if (marker) {
    marker.setLatLng(position);
  } else {
    const icon = L.divIcon({ className: 'drone-icon', iconSize: [14, 14] });
    marker = L.marker(position, { icon }).addTo(map);
    map.setView(position, 17);
  }
  points.push(position);
  if (points.length > 200) points.shift();
  path.setLatLngs(points);
}

// ---- Attitude indicator -------------------------------------------------- //

const canvas = $('attitude-canvas');
const ctx = canvas.getContext('2d');
const CX = canvas.width / 2;
const CY = canvas.height / 2;
const RADIUS = 80;
const PIXELS_PER_DEGREE = 2;

function line(x1, y1, x2, y2) {
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x2, y2);
  ctx.stroke();
}

function drawAttitude(roll, pitch) {
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.save();
  ctx.beginPath();
  ctx.arc(CX, CY, RADIUS, 0, Math.PI * 2);
  ctx.clip();

  // Rolling right tilts the horizon left; pitching up moves it down.
  ctx.translate(CX, CY);
  ctx.rotate((-roll * Math.PI) / 180);
  ctx.translate(0, pitch * PIXELS_PER_DEGREE);

  const far = 1000; // always covers the dial, however steep the attitude
  ctx.fillStyle = '#1f4068';
  ctx.fillRect(-far, -far, far * 2, far);
  ctx.fillStyle = '#6b3a1f';
  ctx.fillRect(-far, 0, far * 2, far);

  ctx.strokeStyle = '#ffffff88';
  ctx.lineWidth = 1;
  line(-far, 0, far, 0);
  ctx.strokeStyle = '#ffffff55';
  for (let degrees = -30; degrees <= 30; degrees += 10) {
    if (degrees === 0) continue;
    const half = degrees % 20 === 0 ? 30 : 18;
    line(-half, -degrees * PIXELS_PER_DEGREE, half, -degrees * PIXELS_PER_DEGREE);
  }
  ctx.restore();

  ctx.beginPath();
  ctx.arc(CX, CY, RADIUS, 0, Math.PI * 2);
  ctx.strokeStyle = '#30363d';
  ctx.lineWidth = 2;
  ctx.stroke();

  ctx.strokeStyle = '#f0c040';
  line(CX - 30, CY, CX - 10, CY);
  line(CX + 10, CY, CX + 30, CY);
  line(CX, CY - 8, CX, CY + 8);
}

drawAttitude(0, 0);

// ---- Telemetry ----------------------------------------------------------- //

let lastTelemetry = 0;
let linkLost = false;

function showTelemetry(d) {
  lastTelemetry = Date.now();

  setNumber('alt', d.alt, 1);
  setText('heading', d.heading, '°');
  setNumber('groundspeed', d.groundspeed, 1, ' m/s');
  setNumber('airspeed', d.airspeed, 1, ' m/s');
  setNumber('roll', d.roll, 1, '°');
  setNumber('pitch', d.pitch, 1, '°');
  setNumber('yaw', d.yaw, 1, '°');
  setText('mode-badge', d.mode);

  $('armed').textContent = d.armed ? 'YES' : 'NO';
  $('armed').className = d.armed ? 'warn' : '';
  $('ekf').textContent = d.ekf_ok ? 'OK' : 'FAIL';
  $('ekf').className = d.ekf_ok ? 'ok' : 'danger';

  const battery = d.battery_level;
  setText('battery-pct', battery, '%');
  setText('battery-v', d.battery_voltage);
  $('battery-fill').style.width = `${battery ?? 0}%`;
  $('battery-fill').style.background =
    battery > 50 ? '#3fb950' : battery > 20 ? '#d29922' : '#f85149';

  setText('lat', d.lat);
  setText('lon', d.lon);
  setText('gps-fix', GPS_FIX[d.gps_fix] ?? d.gps_fix);
  setText('satellites', d.satellites);

  drawAttitude(d.roll ?? 0, d.pitch ?? 0);
  updateMap(d.lat, d.lon);

  const lost = d.heartbeat_age === null || d.heartbeat_age > LINK_LOST_AFTER_S;
  if (lost !== linkLost) {
    linkLost = lost;
    addLog(lost ? 'Vehicle link lost' : 'Vehicle link restored', lost ? 'bad' : 'good');
  }
}

function refreshStatus() {
  const fresh = Date.now() - lastTelemetry < STALE_AFTER_MS;
  const live = socket.connected && fresh && !linkLost;
  $('panels').classList.toggle('stale', !live);
  $('status-dot').classList.toggle('connected', live);
  $('status-text').textContent = !socket.connected
    ? 'Disconnected'
    : live ? 'Live' : linkLost ? 'Vehicle link lost' : 'No telemetry';
}

// ---- Connection ---------------------------------------------------------- //

// The token arrives in the URL fragment, which browsers never send to a server.
const fromUrl = new URLSearchParams(location.hash.slice(1)).get('token');
if (fromUrl) {
  sessionStorage.setItem(TOKEN_KEY, fromUrl);
  history.replaceState(null, '', location.pathname);
}
window.addEventListener('hashchange', () => location.reload()); // a new link was pasted

const buttons = document.querySelectorAll('[data-action]');
const socket = io({
  autoConnect: false,
  auth: (send) => send({ token: sessionStorage.getItem(TOKEN_KEY) }),
});

socket.on('connect', () => {
  $('login').hidden = true;
  buttons.forEach((button) => { button.disabled = false; });
  addLog('Connected', 'good');
  refreshStatus();
});

socket.on('disconnect', () => {
  buttons.forEach((button) => { button.disabled = true; });
  addLog('Disconnected', 'warn');
  refreshStatus();
});

socket.on('connect_error', (error) => {
  if (error.message !== 'unauthorized') return; // network trouble retries by itself
  if (sessionStorage.getItem(TOKEN_KEY)) $('login-message').textContent = 'That token was not accepted.';
  sessionStorage.removeItem(TOKEN_KEY);
  $('login').hidden = false;
  $('token').focus();
});

socket.on('telemetry', showTelemetry);

$('login').querySelector('form').addEventListener('submit', (event) => {
  event.preventDefault();
  sessionStorage.setItem(TOKEN_KEY, $('token').value.trim());
  $('token').value = '';
  socket.connect();
});

// ---- Commands ------------------------------------------------------------ //

function sendCommand(action) {
  if (action === 'arm' && !confirm('Arm the motors? Keep clear of the propellers.')) return;
  socket.timeout(5000).emit('command', { action }, (error, reply) => {
    if (error) addLog(`${action.toUpperCase()}: no reply from the server`, 'bad');
    else addLog(reply.message, reply.ok ? 'good' : 'bad');
  });
}

buttons.forEach((button) => {
  button.addEventListener('click', () => sendCommand(button.dataset.action));
});

setInterval(refreshStatus, 1000);
socket.connect();

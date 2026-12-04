/* Scout console front end. No frameworks, no internet: everything is served by the robot. */
'use strict';
const $ = (id) => document.getElementById(id);
const S = { state: {}, pin: localStorage.getItem('scoutPin') || '', mapImg: null, mapVer: -1,
  mapLoading: false, lastMapFetch: 0, trail: [], view: { s: 0, x: 0, y: 0 }, follow: true, fitted: false };

// /map shows only the map; the console page (/) only links to it and never downloads map images (keeps it quick)
// Standalone map console (4 Dec 2026): the map and depth views live only here, on the robot's own network
// (USB/Wi-Fi or an SSH tunnel). The operator site shows only what travels over ESP-NOW.
const MAP_PAGE = true;

const fmtT = (t) => new Date(t * 1000).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));

function notice(html) { const n = $('notice'); if (!html) { n.hidden = true; return; } n.innerHTML = html; n.hidden = false; }

async function api(path, body) {
  const headers = { 'Content-Type': 'application/json' };
  if (S.pin) headers['X-Pin'] = S.pin;
  try {
    const r = await fetch(path, { method: 'POST', headers, body: JSON.stringify(body || {}) });
    const j = await r.json();
    if (r.status === 403) { await askPin(); return api(path, body); }
    return j;
  } catch (e) { return { ok: false, reason: 'robot not reachable' }; }
}
function askPin() {
  return new Promise((res) => {
    const d = $('pinDlg'); $('pinInput').value = '';
    d.addEventListener('close', () => { S.pin = $('pinInput').value.trim(); localStorage.setItem('scoutPin', S.pin); res(); }, { once: true });
    d.showModal();
  });
}

/* ------------------------------------------------------------ chat / commands */
function addMsg(box, cls, text, t) {
  const el = document.createElement('div');
  el.className = 'msg ' + cls;
  el.innerHTML = esc(text) + `<time>${fmtT(t || Date.now() / 1000)}</time>`;
  const log = $(box);
  if (log.firstElementChild && log.firstElementChild.classList.contains('muted')) log.innerHTML = '';
  log.appendChild(el);
  while (log.children.length > 60) log.removeChild(log.firstChild);
  log.scrollTop = log.scrollHeight;
}
const sentByMe = new Set();
async function sendCommand(text) {
  text = (text || '').trim();
  if (!text) return;
  sentByMe.add(text);
  const r = await api('/api/command', { text });
  if (!r.ok && !r.blocked) {   // blocked ones come back as a 'command' event for every viewer
    addMsg('chat', 'blocked', `"${text}": ${r.reason || 'not sent'}`);
    sentByMe.delete(text);
  }
  $('cmdText').value = '';
}
$('cmdForm').addEventListener('submit', (e) => { e.preventDefault(); sendCommand($('cmdText').value); });
document.querySelectorAll('.chip').forEach((b) => b.addEventListener('click', () => sendCommand(b.dataset.cmd)));
$('stopBtn').addEventListener('click', async () => {
  const r = await api('/api/stop');
  if (!r.ok) addMsg('chat', 'blocked', 'STOP: ' + (r.reason || 'not sent'));
});
$('describeBtn').addEventListener('click', async () => {
  const r = await api('/api/describe');
  $('describeBtn').textContent = r.ok ? 'Asked…' : 'Wait…';
  setTimeout(() => { $('describeBtn').textContent = 'Describe now'; }, 2500);
});

/* ------------------------------------------------------------ live events */
function connect() {
  const es = new EventSource('/events');
  es.addEventListener('open', () => { $('conn').textContent = 'connected · ' + location.host; });
  es.addEventListener('error', () => { $('conn').textContent = 'reconnecting…'; });
  es.addEventListener('hello', (e) => {
    const h = JSON.parse(e.data).history;
    $('chat').innerHTML = ''; $('captions').innerHTML = '';
    const merged = [...h.command.map((m) => ['command', m]), ...h.response.map((m) => ['response', m])].sort((a, b) => a[1].t - b[1].t);
    merged.forEach(([k, m]) => onChat(k, m));
    h.caption.forEach(onCaption);
    if (h.alert.length) { $('alerts').innerHTML = ''; h.alert.forEach(onAlert); }
  });
  es.addEventListener('state', (e) => { S.state = JSON.parse(e.data); renderState(); });
  es.addEventListener('caption', (e) => onCaption(JSON.parse(e.data)));
  es.addEventListener('response', (e) => onChat('response', JSON.parse(e.data)));
  es.addEventListener('command', (e) => onChat('command', JSON.parse(e.data)));
  es.addEventListener('alert', (e) => onAlert(JSON.parse(e.data)));
  es.addEventListener('nav', (e) => { const m = JSON.parse(e.data); addMsg('chat', 'bot', `Navigation ${m.status.toLowerCase()}.`, m.t); });
}
function onChat(kind, m) {
  if (kind === 'response') return addMsg('chat', 'bot', m.text, m.t);
  if (m.sent) addMsg('chat', 'me', m.text, m.t);
  else addMsg('chat', 'blocked', `"${m.text}" not sent: ${m.reason}`, m.t);
}
function onCaption(m) {
  $('caption').innerHTML = esc(m.text) + `<time>${fmtT(m.t)}</time>`;
  const box = $('captions');
  const el = document.createElement('div'); el.className = 'msg';
  el.innerHTML = esc(m.text) + `<time>${fmtT(m.t)}</time>`;
  box.prepend(el);
  while (box.children.length > 8) box.removeChild(box.lastChild);
}
function onAlert(m) {
  const box = $('alerts');
  if (box.firstElementChild && box.firstElementChild.classList.contains('muted')) box.innerHTML = '';
  const el = document.createElement('div');
  el.className = 'alert ' + esc(m.level);
  el.innerHTML = `<time>${fmtT(m.t)}</time><b>${esc(m.level)} · ${esc((m.event || '').replace(/_/g, ' '))}</b><br>${esc(m.message || m.label)}`;
  box.prepend(el);
  while (box.children.length > 40) box.removeChild(box.lastChild);
}
$('clearAlerts').addEventListener('click', () => { $('alerts').innerHTML = '<span class="muted">No alerts.</span>'; });

/* ------------------------------------------------------------ state rendering */
const pill = (cls, text) => `<span class="pill ${cls}">${esc(text)}</span>`;
function renderState() {
  const s = S.state, cfg = s.config || {}, lock = s.lock || {}, age = s.age || {};
  document.body.classList.toggle('viewonly', !cfg.operator_panels);
  if (cfg.depth_max_m && cfg.depth_max_m !== IMG.ticksFor) depthTicks(cfg.depth_max_m);
  if (cfg.height_max_m && cfg.height_max_m !== S.heightTicksFor) heightTicks(cfg.height_max_m);
  const mc = s.map_color;
  $('mapColorInfo').textContent = S.mapMode === 'plain' ? '' : !mc ? 'colour view: waiting for the 3-D map cloud…'
    : mc.flat ? 'This map was started without 3-D points, so there are no heights. Start a new map to get them.'
    : S.mapMode === 'photo' ? `top-down camera colours · ${mc.points.toLocaleString()} points`
    : `obstacles coloured by height above the floor · ${mc.points.toLocaleString()} points`;
  const dp = s.depth;
  $('depthInfo').textContent = dp ? `centre ${dp.center_m === null ? 'no return' : dp.center_m.toFixed(2) + ' m'} · ${(dp.valid * 100).toFixed(0)}% pixels valid · ${dp.w}×${dp.h}` : '';
  // lock badge
  const lb = $('lockBadge');
  if (lock.motion_allowed) { lb.textContent = 'MOTION ENABLED'; lb.className = 'badge warn'; }
  else { lb.textContent = 'MOTORS LOCKED'; lb.className = 'badge'; }
  lb.title = (lock.reasons || []).join('\n') || 'Motion commands allowed';
  // safety badge
  const safety = s.safety || 'UNKNOWN';
  const sb = $('safetyBadge');
  sb.textContent = safety === 'OK' ? 'SAFETY OK' : safety.startsWith('STOP') ? 'SAFETY STOP' : 'SAFETY ?';
  sb.className = 'badge ' + (safety === 'OK' ? 'ok' : safety.startsWith('STOP') ? '' : 'warn');
  sb.title = safety;
  $('modeBadge').textContent = (s.mode || 'MODE ?').replace('_', ' ');
  $('viewers').textContent = `${s.viewers || 0} viewer${s.viewers === 1 ? '' : 's'}`;

  const p = s.pose || {}, sys = s.system || {};
  const pose = p.map || p.odom;
  const poseTxt = pose ? `x ${pose[0].toFixed(2)} m, y ${pose[1].toFixed(2)} m, ${(pose[2] * 180 / Math.PI).toFixed(0)}° <span class="muted">(${p.map ? 'map' : 'odom'})</span>` : '<span class="muted">unknown</span>';
  const gate = s.gate || 'UNKNOWN';
  const motors = s.motors_enabled;
  const rows = [
    ['Pose', poseTxt],
    ['Speed', p.v !== undefined ? `${p.v.toFixed(2)} m/s, ${p.w.toFixed(2)} rad/s` : '<span class="muted">—</span>'],
    ['Motion gate', pill(gate === 'FORWARDING' ? 'warn' : gate === 'LOCKED' ? 'bad' : gate.startsWith('STOPPED') ? 'bad' : 'off', gate)],
    ['Base motors', pill(motors === true ? 'warn' : motors === false ? 'bad' : 'off', motors === true ? 'ENABLED' : motors === false ? 'LOCKED' : 'unknown')],
    ['Safety', pill(safety === 'OK' ? 'ok' : safety === 'UNKNOWN' ? 'off' : 'bad', safety)],
    ['Front floor sensor', cfg.floor_sensor_fitted ? pill('ok', 'fitted') : pill('off', 'not fitted yet')],
    ['Active goal', esc(s.goal || 'idle')],
    ['Web commands', !cfg.operator_panels ? pill('ok', 'view-only · commands go over the radio link') : cfg.allow_motion_commands ? pill('warn', 'motion allowed when unlocked') : pill('ok', 'talk only, no motion')],
    ['CPU', sys.load1 !== undefined ? `load ${sys.load1.toFixed(1)} / ${sys.cpus} cores` + (sys.cpu_temp_c ? `, ${sys.cpu_temp_c.toFixed(0)} °C` : '') : '—'],
    ['Memory', sys.mem_used_mb ? `${(sys.mem_used_mb / 1024).toFixed(1)} / ${(sys.mem_total_mb / 1024).toFixed(1)} GB` : '—'],
  ];
  $('kv').innerHTML = rows.map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');

  const links = [['/odometry/filtered', 'odometry', 2], ['/map', 'map', 15], ['map->odom', 'map→odom', 3],
    ['/safety/status', 'safety', 1e9], ['/safety/stop', 'safety stop', 2], ['/cmd_vel_gate/state', 'gate', 1e9],
    ['/base_controller/motors_enabled', 'base', 3], ['/vlm/caption', 'VLM', 45], ['/semantic_descriptions', 'detections', 10],
    ['/camera/aligned_depth_to_color/image_raw', 'depth', 3]];
  $('fresh').innerHTML = links.map(([t, name, max]) => {
    const a = age[t];
    const cls = a === undefined ? '' : a <= max ? 'ok' : 'stale';
    const txt = a === undefined ? 'none' : a < 60 ? `${a.toFixed(0)} s` : `${(a / 60).toFixed(0)} min`;
    return `<span class="${cls}" title="${esc(t)}">${name} · ${txt}</span>`;
  }).join('');

  // objects
  const sc = s.scene;
  $('objects').innerHTML = sc && sc.objects ? sc.objects.map((o) => `<span class="obj" title="${esc(o.desc)}"><b>${esc(o.label)}</b>${o.dist ? ' ' + o.dist.toFixed(1) + ' m' : ''}</span>`).join('') : '';

  // map + trail
  if (pose) {
    const last = S.trail[S.trail.length - 1];
    if (!last || Math.hypot(last[0] - pose[0], last[1] - pose[1]) > 0.05) { S.trail.push([pose[0], pose[1]]); if (S.trail.length > 600) S.trail.shift(); }
  }
  const m = s.map;
  if (m) {
    $('mapInfo').textContent = `${(m.w * m.res).toFixed(1)} × ${(m.h * m.res).toFixed(1)} m · free ${m.free_m2 ?? '?'} m² · walls ${m.occ_m2 ?? '?'} m² · ${(m.res * 100).toFixed(0)} cm cells`;
    if (m.session !== S.mapSession) {   // a new map was started: forget the old picture, path and zoom
      if (S.mapSession !== undefined) { S.mapImg = null; S.trail = []; S.fitted = false; S.mapVer = null; S.lastMapFetch = 0; }
      S.mapSession = m.session;
    }
    const stale = m.version !== S.mapVer || (S.mapMode !== 'plain' && Date.now() - S.lastMapFetch > 3000);
    if (stale && !S.mapLoading && Date.now() - S.lastMapFetch > 2000) loadMap(m.version);
  }
  drawMap();
}

/* ------------------------------------------------------------ map */
S.mapMode = localStorage.getItem('scoutMapMode') || 'height';
function setMapMode(mode) {
  S.mapMode = mode; localStorage.setItem('scoutMapMode', mode);
  document.querySelectorAll('[data-mapmode]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.mapmode === mode)));
  $('heightBar').hidden = mode !== 'height';
  S.mapVer = null; S.lastMapFetch = 0;
  if (S.state.map && !S.mapLoading) loadMap(S.state.map.version);
}
function heightTicks(max) {
  S.heightTicksFor = max;
  const el = $('heightTicks'); el.innerHTML = '';
  for (let m = 0; m <= max + 1e-6; m += 0.5) {
    const t = document.createElement('span'); t.style.left = `${(m / max) * 100}%`; t.textContent = `${+m.toFixed(1)} m`; el.appendChild(t);
  }
}
const cv = $('map'), ctx = cv.getContext('2d');
function loadMap(ver) {
  if (!MAP_PAGE) return;
  S.mapLoading = true; S.lastMapFetch = Date.now();
  const img = new Image();
  img.onload = () => { S.mapImg = img; S.mapVer = ver; S.mapLoading = false; if (!S.fitted) fitMap(); drawMap(); };
  img.onerror = () => { S.mapLoading = false; };
  img.src = S.mapMode === 'plain' ? '/map.png?v=' + ver : `/map_color.png?mode=${S.mapMode}&v=${ver}&t=${Date.now()}`;
}
function sizeCanvas() {
  const r = cv.getBoundingClientRect(), d = window.devicePixelRatio || 1;
  if (cv.width !== Math.round(r.width * d) || cv.height !== Math.round(r.height * d)) { cv.width = Math.round(r.width * d); cv.height = Math.round(r.height * d); }
  return d;
}
// world (m) -> canvas px. View: s = px per metre, (x,y) = world point at canvas centre.
function w2c(wx, wy) { const v = S.view; return [cv.width / 2 + (wx - v.x) * v.s, cv.height / 2 - (wy - v.y) * v.s]; }
function c2w(cx, cy) { const v = S.view; return [v.x + (cx - cv.width / 2) / v.s, v.y - (cy - cv.height / 2) / v.s]; }
function fitMap() {
  const m = S.state.map; if (!m) return;
  sizeCanvas();
  const W = m.w * m.res, H = m.h * m.res;
  S.view.s = Math.max(10, Math.min(cv.width / W, cv.height / H) * 0.92);
  S.view.x = m.ox + W / 2; S.view.y = m.oy + H / 2; S.fitted = true;
}
function drawMap() {
  if (!MAP_PAGE) return;
  const d = sizeCanvas();
  ctx.setTransform(1, 0, 0, 1, 0, 0);
  ctx.fillStyle = '#C4BA98'; ctx.fillRect(0, 0, cv.width, cv.height);   // = unknown colour of the map PNG
  const s = S.state, m = s.map, p = s.pose || {};
  const pose = p.map || (m ? null : p.odom);
  if (!S.view.s) S.view.s = 60 * d;
  if (S.follow && pose) { S.view.x = pose[0]; S.view.y = pose[1]; }
  // grid lines every metre
  ctx.strokeStyle = 'rgba(66,77,28,.13)'; ctx.lineWidth = 1;
  const [x0, y1] = c2w(0, 0), [x1, y0] = c2w(cv.width, cv.height);
  for (let gx = Math.floor(x0); gx <= x1; gx++) { const [cx] = w2c(gx, 0); ctx.beginPath(); ctx.moveTo(cx, 0); ctx.lineTo(cx, cv.height); ctx.stroke(); }
  for (let gy = Math.floor(y0); gy <= y1; gy++) { const [, cy] = w2c(0, gy); ctx.beginPath(); ctx.moveTo(0, cy); ctx.lineTo(cv.width, cy); ctx.stroke(); }
  if (m && S.mapImg) {
    const [cx, cy] = w2c(m.ox, m.oy + m.h * m.res);
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(S.mapImg, cx, cy, m.w * m.res * S.view.s, m.h * m.res * S.view.s);
  }
  // trail
  if (S.trail.length > 1) {
    ctx.strokeStyle = 'rgba(183,129,26,.75)'; ctx.lineWidth = 2 * d; ctx.lineJoin = 'round'; ctx.beginPath();
    S.trail.forEach(([x, y], i) => { const [cx, cy] = w2c(x, y); i ? ctx.lineTo(cx, cy) : ctx.moveTo(cx, cy); });
    ctx.stroke();
  }
  // robot (footprint ~ 0.32 m wide)
  if (pose) {
    const [cx, cy] = w2c(pose[0], pose[1]);
    const r = Math.max(9 * d, 0.16 * S.view.s);
    ctx.save(); ctx.translate(cx, cy); ctx.rotate(-pose[2]);
    ctx.fillStyle = 'rgba(107,122,42,.16)'; ctx.beginPath(); ctx.arc(0, 0, r * 1.25, 0, 7); ctx.fill();
    ctx.fillStyle = '#6B7A2A'; ctx.strokeStyle = '#FFFDF7'; ctx.lineWidth = 2 * d;
    ctx.beginPath(); ctx.moveTo(r * 1.3, 0); ctx.lineTo(-r * 0.8, r * 0.85); ctx.lineTo(-r * 0.4, 0); ctx.lineTo(-r * 0.8, -r * 0.85); ctx.closePath();
    ctx.fill(); ctx.stroke(); ctx.restore();
  }
  if (!m) {
    ctx.fillStyle = '#7D7F68'; ctx.font = `${13 * d}px system-ui`; ctx.textAlign = 'center';
    ctx.fillText('No map yet (is RTAB-Map running?)', cv.width / 2, 24 * d);
  }
  // scale bar
  const metres = S.view.s > 120 * d ? 0.5 : S.view.s > 40 * d ? 1 : S.view.s > 15 * d ? 2 : 5;
  const len = metres * S.view.s, bx = 12 * d, by = cv.height - 14 * d;
  ctx.strokeStyle = '#424D1C'; ctx.lineWidth = 3 * d; ctx.beginPath(); ctx.moveTo(bx, by); ctx.lineTo(bx + len, by); ctx.stroke();
  ctx.fillStyle = '#424D1C'; ctx.font = `${11 * d}px system-ui`; ctx.textAlign = 'left'; ctx.fillText(`${metres} m`, bx, by - 6 * d);
}
(function mapInput() {
  let drag = null; const pts = new Map(); let pinch = null;
  const pos = (e) => { const r = cv.getBoundingClientRect(), d = devicePixelRatio || 1; return [(e.clientX - r.left) * d, (e.clientY - r.top) * d]; };
  const setFollow = (on) => { S.follow = on; $('followBtn').setAttribute('aria-pressed', String(on)); };
  cv.addEventListener('pointerdown', (e) => { cv.setPointerCapture(e.pointerId); pts.set(e.pointerId, pos(e)); drag = pos(e); });
  cv.addEventListener('pointermove', (e) => {
    const p = pos(e);
    const w = c2w(p[0], p[1]); $('mapHover').textContent = `${w[0].toFixed(2)}, ${w[1].toFixed(2)} m`;
    if (!pts.has(e.pointerId)) return;
    pts.set(e.pointerId, p);
    if (pts.size === 2) {
      const [a, b] = [...pts.values()], dist = Math.hypot(a[0] - b[0], a[1] - b[1]);
      if (pinch) S.view.s = Math.min(800, Math.max(5, S.view.s * dist / pinch));
      pinch = dist; drawMap(); return;
    }
    if (drag) { setFollow(false); S.view.x -= (p[0] - drag[0]) / S.view.s; S.view.y += (p[1] - drag[1]) / S.view.s; drag = p; drawMap(); }
  });
  const end = (e) => { pts.delete(e.pointerId); pinch = null; drag = pts.size ? [...pts.values()][0] : null; };
  cv.addEventListener('pointerup', end); cv.addEventListener('pointercancel', end);
  cv.addEventListener('wheel', (e) => {
    e.preventDefault();
    const p = pos(e), before = c2w(p[0], p[1]);
    S.view.s = Math.min(800, Math.max(5, S.view.s * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
    if (!S.follow) { const after = c2w(p[0], p[1]); S.view.x += before[0] - after[0]; S.view.y += before[1] - after[1]; }
    drawMap();
  }, { passive: false });
  document.querySelectorAll('[data-mapmode]').forEach((b) => b.addEventListener('click', () => setMapMode(b.dataset.mapmode)));
  setMapMode(S.mapMode);
  $('followBtn').addEventListener('click', () => { setFollow(!S.follow); drawMap(); });
  $('fitBtn').addEventListener('click', () => { setFollow(false); fitMap(); drawMap(); });
  window.addEventListener('resize', drawMap);
})();

/* ------------------------------------------------------------ depth / colour image (testing view) */
const IMG = { kind: 'depth', busy: false, pal: localStorage.getItem('scoutDepthPal') || 'rainbow', ticksFor: 0 };
function depthTicks(max) {
  IMG.ticksFor = max;
  const step = max > 6 ? 2 : max > 2.5 ? 1 : 0.5, el = $('depthTicks');
  el.innerHTML = '';
  for (let m = 0; m <= max + 1e-6; m += step) {
    const t = document.createElement('span');
    t.style.left = `${(m / max) * 100}%`; t.textContent = `${+m.toFixed(1)} m`; el.appendChild(t);
  }
}
function depthPal(pal) {
  IMG.pal = pal; localStorage.setItem('scoutDepthPal', pal);
  document.querySelector('.depthbar').classList.toggle('olive', pal === 'olive');
  $('palBtn').textContent = pal === 'olive' ? 'Rainbow colours' : 'Olive colours';
}
function imgTick() {
  if (IMG.busy || document.hidden) return;
  IMG.busy = true;
  fetch(`/image/${IMG.kind}.jpg${IMG.kind === 'depth' ? '?p=' + IMG.pal : ''}`, { cache: 'no-store' }).then((r) => (r.status === 200 ? r.blob() : null)).then((b) => {
    const el = $('depthImg');
    if (b) {
      const old = el.src; el.src = URL.createObjectURL(b); if (old.startsWith('blob:')) URL.revokeObjectURL(old);
      el.classList.add('on'); $('depthWait').hidden = true;
    } else { $('depthWait').hidden = false; }
  }).catch(() => {}).finally(() => { IMG.busy = false; });
}
function imgKind(kind) {
  IMG.kind = kind;
  $('depthBtn').setAttribute('aria-pressed', String(kind === 'depth'));
  $('colorBtn').setAttribute('aria-pressed', String(kind === 'color'));
  document.querySelector('.depthbar').style.visibility = kind === 'depth' ? 'visible' : 'hidden';
  $('palBtn').hidden = kind !== 'depth';
  $('depthImg').classList.remove('on'); $('depthWait').hidden = false;
  imgTick();
}
$('depthBtn').addEventListener('click', () => imgKind('depth'));
$('colorBtn').addEventListener('click', () => imgKind('color'));
$('palBtn').addEventListener('click', () => depthPal(IMG.pal === 'olive' ? 'rainbow' : 'olive'));
depthPal(IMG.pal); depthTicks(4);
setInterval(imgTick, 700);

/* ------------------------------------------------------------ start */
connect();
drawMap();
let sttStarted = false;               // voice only on the full console, once the first state has arrived
setInterval(() => { if (!sttStarted && typeof sttSetup === 'function' && (S.state.config || {}).operator_panels) { sttStarted = true; sttSetup(); } }, 500);
setInterval(drawMap, 1000);

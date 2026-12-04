/* Scout operator site: the Wi-Fi part (map, depth/colour camera, robot details), same views as the robot's own
   test page (http://<jetson>:8080). Used only while operator.js has found the robot's map server (V.base);
   everything else (status, commands, the explore question) goes over the ESP-NOW radio.
   Needs from operator.js: $, esc, pill, localFetch, viewOff. */
'use strict';
const WV = {
  base: null, st: {}, timer: null, busy: false, fails: 0,
  mapImg: null, mapVer: null, mapLoading: false, lastMapFetch: 0, mapSession: undefined,
  trail: [], view: { s: 0, x: 0, y: 0 }, follow: false, fitted: false, userMoved: false,
  mode: localStorage.getItem('scoutOp.mapMode') || 'height',
  img: { kind: 'depth', busy: false, pal: localStorage.getItem('scoutOp.depthPal') || 'rainbow' },
  heightTicksFor: 0, depthTicksFor: 0,
};

WV.start = function (base) {
  if (WV.base !== base) { WV.mapImg = null; WV.mapVer = null; WV.trail = []; WV.fitted = false; WV.mapSession = undefined; }
  WV.base = base; WV.fails = 0;
  clearInterval(WV.timer);
  WV.timer = setInterval(WV.tick, 1000);
  WV.tick();
};
WV.stop = function () { WV.base = null; clearInterval(WV.timer); WV.timer = null; };

WV.get = async function (path, ms) {
  const r = await localFetch(WV.base + path, ms || 4000);
  if (!r.ok && r.status !== 204) throw new Error('HTTP ' + r.status);
  return r;
};
WV.tick = async function () {
  if (!WV.base || document.hidden || WV.busy) return;
  WV.busy = true;
  try {
    const r = await WV.get('/api/state');
    WV.st = await r.json();
    WV.fails = 0;
    WV.render();
    WV.imgTick();
  } catch (e) {
    if (++WV.fails >= 3) { viewOff('unreachable'); V.lastProbe = 0; }
  } finally { WV.busy = false; }
};

/* ------------------------------------------------------------ details */
WV.render = function () {
  const s = WV.st, cfg = s.config || {}, age = s.age || {}, sys = s.system || {}, p = s.pose || {};
  if (cfg.depth_max_m && cfg.depth_max_m !== WV.depthTicksFor) WV.depthTicks(cfg.depth_max_m);
  if (cfg.height_max_m && cfg.height_max_m !== WV.heightTicksFor) WV.heightTicks(cfg.height_max_m);
  const mc = s.map_color;
  $('wMapColorInfo').textContent = WV.mode === 'plain' ? '' : !mc ? 'colour view: waiting for the 3-D map cloud…'
    : mc.flat ? 'This map was started without 3-D points, so there are no heights. Reset the map to get them.'
      : WV.mode === 'photo' ? `top-down camera colours · ${mc.points.toLocaleString()} points`
        : `obstacles coloured by height above the floor · ${mc.points.toLocaleString()} points`;
  const dp = s.depth;
  $('wDepthInfo').textContent = WV.img.kind === 'depth' && dp
    ? `centre ${dp.center_m === null ? 'no return' : dp.center_m.toFixed(2) + ' m'} · ${(dp.valid * 100).toFixed(0)}% valid` : '';
  const pose = p.map || p.odom;
  $('wKv').innerHTML = [
    ['Pose', pose ? `x ${pose[0].toFixed(2)}, y ${pose[1].toFixed(2)} m, ${(pose[2] * 180 / Math.PI).toFixed(0)}° <span class="muted">(${p.map ? 'map' : 'odom'})</span>` : '<span class="muted">unknown</span>'],
    ['Active goal', esc(s.goal || 'idle')],
    ['Floor sensor', cfg.floor_sensor_fitted ? pill('ok', 'fitted') : pill('off', 'not fitted yet')],
    ['CPU', sys.load1 !== undefined ? `load ${sys.load1.toFixed(1)} / ${sys.cpus} cores` + (sys.cpu_temp_c ? `, ${sys.cpu_temp_c.toFixed(0)} °C` : '') : '—'],
    ['Memory', sys.mem_used_mb ? `${(sys.mem_used_mb / 1024).toFixed(1)} / ${(sys.mem_total_mb / 1024).toFixed(1)} GB` : '—'],
  ].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');
  const links = [['/odometry/filtered', 'odometry', 2], ['/map', 'map', 15], ['map->odom', 'map→odom', 3],
    ['/safety/status', 'safety', 1e9], ['/cmd_vel_gate/state', 'gate', 1e9], ['/base_controller/motors_enabled', 'base', 3],
    ['/vlm/caption', 'VLM', 45], ['/semantic_descriptions', 'detections', 10], ['/camera/aligned_depth_to_color/image_raw', 'depth', 3]];
  $('wFresh').innerHTML = links.map(([t, name, max]) => {
    const a = age[t];
    const cls = a === undefined ? '' : a <= max ? 'ok' : 'stale';
    const txt = a === undefined ? 'none' : a < 60 ? `${a.toFixed(0)} s` : `${(a / 60).toFixed(0)} min`;
    return `<span class="${cls}" title="${esc(t)}">${name} · ${txt}</span>`;
  }).join('');
  const sc = s.scene;
  const mem = s.memory;
  if (s.memory_total !== undefined) $('wMemTitle').textContent = `Memory: latest ${Math.min(5, s.memory_total)} of ${s.memory_total} object${s.memory_total === 1 ? '' : 's'} Scout has seen`;
  if (mem) $('wMemory').innerHTML = mem.length ? mem.map((o) => `<li title="${esc(o.caption || '')}"><b>${esc(o.label)}</b> at x ${Number(o.x).toFixed(1)}, y ${Number(o.y).toFixed(1)} m <span class="muted">(${esc(o.frame)}, seen ${o.count}×, ${new Date(o.last_seen * 1000).toLocaleTimeString()})</span></li>`).join('') : '<li class="muted">nothing remembered yet</li>';
  $('wObjects').innerHTML = sc && sc.objects ? sc.objects.map((o) => `<span class="obj" title="${esc(o.desc)}"><b>${esc(o.label)}</b>${o.dist ? ' ' + o.dist.toFixed(1) + ' m' : ''}</span>`).join('') : '';

  const mpose = p.map || (s.map ? null : p.odom);
  if (mpose) {
    const last = WV.trail[WV.trail.length - 1];
    if (!last || Math.hypot(last[0] - mpose[0], last[1] - mpose[1]) > 0.05) { WV.trail.push([mpose[0], mpose[1]]); if (WV.trail.length > 600) WV.trail.shift(); }
  }
  const m = s.map;
  if (m) {
    $('wMapInfo').textContent = !m.w ? 'new map: waiting for the first scan' : `${(m.w * m.res).toFixed(1)} × ${(m.h * m.res).toFixed(1)} m · free ${m.free_m2 ?? '?'} m² · walls ${m.occ_m2 ?? '?'} m²`;
    if (m.session !== WV.mapSession) {     // a new map was started: forget the old picture, path and zoom
      if (WV.mapSession !== undefined) { WV.mapImg = null; WV.trail = []; WV.fitted = false; WV.mapVer = null; WV.lastMapFetch = 0; }
      WV.mapSession = m.session;
    }
    const stale = m.w > 0 && m.version !== WV.mapVer || (WV.mode !== 'plain' && Date.now() - WV.lastMapFetch > 3000);
    if (stale && !WV.mapLoading && Date.now() - WV.lastMapFetch > 2000) WV.loadMap(m.version);
  } else $('wMapInfo').textContent = 'waiting for the map';
  WV.draw();
};

/* ------------------------------------------------------------ map */
WV.setMode = function (mode) {
  WV.mode = mode; localStorage.setItem('scoutOp.mapMode', mode);
  document.querySelectorAll('[data-wmapmode]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.wmapmode === mode)));
  $('wHeightBar').hidden = mode !== 'height';
  WV.mapVer = null; WV.lastMapFetch = 0;
  if (WV.base && WV.st.map && !WV.mapLoading) WV.loadMap(WV.st.map.version);
};
WV.heightTicks = function (max) {
  WV.heightTicksFor = max;
  const el = $('wHeightTicks'); el.innerHTML = '';
  for (let m = 0; m <= max + 1e-6; m += 0.5) {
    const t = document.createElement('span'); t.style.left = `${(m / max) * 100}%`; t.textContent = `${+m.toFixed(1)} m`; el.appendChild(t);
  }
};
WV.loadMap = async function (ver) {
  WV.mapLoading = true; WV.lastMapFetch = Date.now();
  try {
    const path = WV.mode === 'plain' ? '/map.png?v=' + ver : `/map_color.png?mode=${WV.mode}&v=${ver}&t=${Date.now()}`;
    const r = await WV.get(path, 6000);
    if (r.status === 204) return;
    const url = URL.createObjectURL(await r.blob());
    const img = new Image();
    await new Promise((res, rej) => { img.onload = res; img.onerror = rej; img.src = url; });
    if (WV.mapImg && WV.mapImg.src.startsWith('blob:')) URL.revokeObjectURL(WV.mapImg.src);
    WV.mapImg = img; WV.mapVer = ver;
    if (!WV.fitted) WV.fit();
    WV.draw();
  } catch (e) { /* next round */ } finally { WV.mapLoading = false; }
};
const wcv = $('wMap'), wctx = wcv.getContext('2d');
WV.size = function () {
  const r = wcv.getBoundingClientRect(), d = window.devicePixelRatio || 1;
  if (wcv.width !== Math.round(r.width * d) || wcv.height !== Math.round(r.height * d)) { wcv.width = Math.round(r.width * d); wcv.height = Math.round(r.height * d); }
  return d;
};
WV.w2c = (wx, wy) => { const v = WV.view; return [wcv.width / 2 + (wx - v.x) * v.s, wcv.height / 2 - (wy - v.y) * v.s]; };
WV.c2w = (cx, cy) => { const v = WV.view; return [v.x + (cx - wcv.width / 2) / v.s, v.y - (cy - wcv.height / 2) / v.s]; };
WV.fit = function () {
  const m = WV.st.map; if (!m || !m.w || !m.h) return;
  WV.size();
  if (wcv.width < 50) return;                               // card not laid out yet
  const W = m.w * m.res, H = m.h * m.res;
  WV.view.s = Math.max(10, Math.min(wcv.width / W, wcv.height / H) * 0.92);
  WV.view.x = m.ox + W / 2; WV.view.y = m.oy + H / 2; WV.fitted = true;
};
WV.draw = function () {
  if ($('viewCard').hidden) return;
  const d = WV.size();
  wctx.setTransform(1, 0, 0, 1, 0, 0);
  wctx.fillStyle = '#C4BA98'; wctx.fillRect(0, 0, wcv.width, wcv.height);   // = unknown colour of the map PNG
  const s = WV.st, m = s.map, p = s.pose || {};
  const pose = p.map || (m ? null : p.odom);
  if (!WV.view.s) WV.view.s = 60 * d;
  if (!WV.userMoved && m && wcv.width > 50) WV.fit();      // keep the whole map in view until the user zooms/pans
  if (WV.follow && pose) { WV.view.x = pose[0]; WV.view.y = pose[1]; }
  wctx.strokeStyle = 'rgba(66,77,28,.13)'; wctx.lineWidth = 1;
  const [x0, y1] = WV.c2w(0, 0), [x1, y0] = WV.c2w(wcv.width, wcv.height);
  for (let gx = Math.floor(x0); gx <= x1; gx++) { const [cx] = WV.w2c(gx, 0); wctx.beginPath(); wctx.moveTo(cx, 0); wctx.lineTo(cx, wcv.height); wctx.stroke(); }
  for (let gy = Math.floor(y0); gy <= y1; gy++) { const [, cy] = WV.w2c(0, gy); wctx.beginPath(); wctx.moveTo(0, cy); wctx.lineTo(wcv.width, cy); wctx.stroke(); }
  if (m && m.w && WV.mapImg) {
    const [cx, cy] = WV.w2c(m.ox, m.oy + m.h * m.res);
    wctx.imageSmoothingEnabled = false;
    wctx.drawImage(WV.mapImg, cx, cy, m.w * m.res * WV.view.s, m.h * m.res * WV.view.s);
  }
  if (WV.trail.length > 1) {
    wctx.strokeStyle = 'rgba(183,129,26,.75)'; wctx.lineWidth = 2 * d; wctx.lineJoin = 'round'; wctx.beginPath();
    WV.trail.forEach(([x, y], i) => { const [cx, cy] = WV.w2c(x, y); i ? wctx.lineTo(cx, cy) : wctx.moveTo(cx, cy); });
    wctx.stroke();
  }
  if (pose) {
    const [cx, cy] = WV.w2c(pose[0], pose[1]);
    const r = Math.max(9 * d, 0.16 * WV.view.s);
    wctx.save(); wctx.translate(cx, cy); wctx.rotate(-pose[2]);
    wctx.fillStyle = 'rgba(107,122,42,.16)'; wctx.beginPath(); wctx.arc(0, 0, r * 1.25, 0, 7); wctx.fill();
    wctx.fillStyle = '#6B7A2A'; wctx.strokeStyle = '#FFFDF7'; wctx.lineWidth = 2 * d;
    wctx.beginPath(); wctx.moveTo(r * 1.3, 0); wctx.lineTo(-r * 0.8, r * 0.85); wctx.lineTo(-r * 0.4, 0); wctx.lineTo(-r * 0.8, -r * 0.85); wctx.closePath();
    wctx.fill(); wctx.stroke(); wctx.restore();
  }
  if (!m) {
    wctx.fillStyle = '#7D7F68'; wctx.font = `${13 * d}px system-ui`; wctx.textAlign = 'center';
    wctx.fillText('No map yet', wcv.width / 2, 24 * d);
  }
  const metres = WV.view.s > 120 * d ? 0.5 : WV.view.s > 40 * d ? 1 : WV.view.s > 15 * d ? 2 : 5;
  const len = metres * WV.view.s, bx = 12 * d, by = wcv.height - 14 * d;
  wctx.strokeStyle = '#424D1C'; wctx.lineWidth = 3 * d; wctx.beginPath(); wctx.moveTo(bx, by); wctx.lineTo(bx + len, by); wctx.stroke();
  wctx.fillStyle = '#424D1C'; wctx.font = `${11 * d}px system-ui`; wctx.textAlign = 'left'; wctx.fillText(`${metres} m`, bx, by - 6 * d);
};
(function mapInput() {
  let drag = null; const pts = new Map(); let pinch = null;
  const pos = (e) => { const r = wcv.getBoundingClientRect(), d = devicePixelRatio || 1; return [(e.clientX - r.left) * d, (e.clientY - r.top) * d]; };
  const setFollow = (on) => { WV.follow = on; $('wFollow').setAttribute('aria-pressed', String(on)); if (on) WV.userMoved = true; };
  wcv.addEventListener('pointerdown', (e) => { wcv.setPointerCapture(e.pointerId); pts.set(e.pointerId, pos(e)); drag = pos(e); });
  wcv.addEventListener('pointermove', (e) => {
    const p = pos(e);
    const w = WV.c2w(p[0], p[1]); $('wHover').textContent = `${w[0].toFixed(2)}, ${w[1].toFixed(2)} m`;
    if (!pts.has(e.pointerId)) return;
    pts.set(e.pointerId, p);
    if (pts.size === 2) {
      const [a, b] = [...pts.values()], dist = Math.hypot(a[0] - b[0], a[1] - b[1]);
      WV.userMoved = true;
      if (pinch) WV.view.s = Math.min(800, Math.max(5, WV.view.s * dist / pinch));
      pinch = dist; WV.draw(); return;
    }
    if (drag) { setFollow(false); WV.userMoved = true; WV.view.x -= (p[0] - drag[0]) / WV.view.s; WV.view.y += (p[1] - drag[1]) / WV.view.s; drag = p; WV.draw(); }
  });
  const end = (e) => { pts.delete(e.pointerId); pinch = null; drag = pts.size ? [...pts.values()][0] : null; };
  wcv.addEventListener('pointerup', end); wcv.addEventListener('pointercancel', end);
  wcv.addEventListener('wheel', (e) => {
    e.preventDefault();
    const p = pos(e), before = WV.c2w(p[0], p[1]);
    WV.userMoved = true;
    WV.view.s = Math.min(800, Math.max(5, WV.view.s * (e.deltaY < 0 ? 1.15 : 1 / 1.15)));
    if (!WV.follow) { const after = WV.c2w(p[0], p[1]); WV.view.x += before[0] - after[0]; WV.view.y += before[1] - after[1]; }
    WV.draw();
  }, { passive: false });
  document.querySelectorAll('[data-wmapmode]').forEach((b) => b.addEventListener('click', () => WV.setMode(b.dataset.wmapmode)));
  $('wFollow').addEventListener('click', () => { setFollow(!WV.follow); WV.draw(); });
  $('wFit').addEventListener('click', () => { setFollow(false); WV.userMoved = false; WV.fit(); WV.draw(); });
  window.addEventListener('resize', WV.draw);
})();

/* ------------------------------------------------------------ depth / colour camera */
WV.depthTicks = function (max) {
  WV.depthTicksFor = max;
  const step = max > 6 ? 2 : max > 2.5 ? 1 : 0.5, el = $('wDepthTicks');
  el.innerHTML = '';
  for (let m = 0; m <= max + 1e-6; m += step) {
    const t = document.createElement('span'); t.style.left = `${(m / max) * 100}%`; t.textContent = `${+m.toFixed(1)} m`; el.appendChild(t);
  }
};
WV.depthPal = function (pal) {
  WV.img.pal = pal; localStorage.setItem('scoutOp.depthPal', pal);
  $('wDepthBar').classList.toggle('olive', pal === 'olive');
  $('wPalBtn').textContent = pal === 'olive' ? 'Rainbow colours' : 'Olive colours';
};
WV.imgTick = async function () {
  const I = WV.img; if (I.busy || !WV.base) return;
  I.busy = true;
  try {
    const r = await WV.get(`/image/${I.kind}.jpg${I.kind === 'depth' ? '?p=' + I.pal : ''}`);
    const el = $('viewDepth');
    if (r.status === 200) {
      const old = el.src; el.src = URL.createObjectURL(await r.blob()); if (old.startsWith('blob:')) URL.revokeObjectURL(old);
      el.classList.add('on'); $('viewDepthNone').hidden = true;
    } else $('viewDepthNone').hidden = false;
  } catch (e) { /* next round */ } finally { I.busy = false; }
};
WV.imgKind = function (kind) {
  WV.img.kind = kind;
  $('wDepthBtn').setAttribute('aria-pressed', String(kind === 'depth'));
  $('wColorBtn').setAttribute('aria-pressed', String(kind === 'color'));
  $('wDepthBar').style.visibility = kind === 'depth' ? 'visible' : 'hidden';
  $('wPalBtn').hidden = kind !== 'depth';
  $('viewDepth').classList.remove('on'); $('viewDepthNone').hidden = false;
  WV.imgTick();
};
$('wDepthBtn').addEventListener('click', () => WV.imgKind('depth'));
$('wColorBtn').addEventListener('click', () => WV.imgKind('color'));
$('wPalBtn').addEventListener('click', () => WV.depthPal(WV.img.pal === 'olive' ? 'rainbow' : 'olive'));
setInterval(() => { if (WV.base && !document.hidden) WV.imgTick(); }, 700);
WV.depthPal(WV.img.pal); WV.depthTicks(4); WV.heightTicks(2); WV.setMode(WV.mode);

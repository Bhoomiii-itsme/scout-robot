/* Scout operator site: talks to the robot through a radio plugged into THIS computer (Web Serial):
   an ESP32 running firmware/scout_espnow_bridge (ESP-NOW), or a LoRa module.
   Protocol: see robot_ws/src/scout_web/scout_web/radio_link.py. One ASCII line per packet, "<body>*XX".
   Motion is decided on the robot: it refuses motion text while either motor lock is on. */
'use strict';
const $ = (id) => document.getElementById(id);
const S = { state: { config: {} }, status: null, statusAt: 0, lastRx: 0, rssi: null, link: 'ok', pairedWith: '' };
const LS = (k, d) => localStorage.getItem('scoutOp.' + k) ?? d;
const setLS = (k, v) => localStorage.setItem('scoutOp.' + k, v);
const fmtT = (t) => new Date(t).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit', second: '2-digit' });
const esc = (s) => String(s ?? '').replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
function notice(html) { const n = $('notice'); if (!html) { n.hidden = true; return; } n.innerHTML = html; n.hidden = false; }

/* ------------------------------------------------------------ protocol */
function checksum(body) { let c = 0; for (const b of new TextEncoder().encode(body)) c ^= b; return c.toString(16).toUpperCase().padStart(2, '0'); }
function frame(body) {
  body = body.replace(/[^\x20-\x7E]/g, '?').replace(/\*/g, ' ').slice(0, 197);
  return `${body}*${checksum(body)}`;
}
function unframe(line) {
  line = line.trim();
  if (line.length < 4 || line[line.length - 3] !== '*') return null;
  const body = line.slice(0, -3);
  return checksum(body) === line.slice(-2).toUpperCase() ? body : null;
}
function parseStatus(body) {
  const out = {}; const t = body.split(/\s+/);
  out.seq = t[1];
  for (const tok of t.slice(2)) {
    const k = tok[0], v = tok.slice(1);
    if (k === 'L') out.locked = v === '1';
    else if (k === 'G') out.gate = { L: 'LOCKED', F: 'FORWARDING', S: 'STOPPED' }[v] || 'UNKNOWN';
    else if (k === 'F') out.safety = { O: 'OK', S: 'STOP' }[v] || 'UNKNOWN';
    else if (k === 'M') out.mode = { A: 'AUTONOMOUS', H: 'HUMAN MONITORING' }[v] || 'UNKNOWN';
    else if (k === 'E') out.explore = { '-': 'NOT_READY', W: 'WAITING', Y: 'APPROVED', N: 'NOT_YET' }[v] || 'UNKNOWN';
    else if (k === 'B') out.master = v === '1';
    else if (k === 'N') out.net = (v === '-' || !v) ? [] : v.split(',').filter((a) => /^[\d.]+$/.test(a));
    else if (k === 'P') { const p = v.split(',').map(Number); if (p.length === 3 && p.every(Number.isFinite)) out.pose = p; }
    else if (k === 'V') out.v = Number(v);
  }
  return out;
}

/* ------------------------------------------------------------ radio (Web Serial) */
const R = { port: null, writer: null, reader: null, queue: [], lastTx: 0, pumping: false };
async function connectRadio() {
  if (!('serial' in navigator)) {
    notice('This browser cannot reach USB serial devices. Use <b>Chrome or Edge</b> on a computer (Web Serial).');
    return;
  }
  if (R.port) return disconnectRadio();
  try {
    const port = await navigator.serial.requestPort();
    await port.open({ baudRate: Number($('baudSel').value) });
    R.port = port;
    R.writer = port.writable.getWriter();
    $('connectBtn').textContent = 'Disconnect'; $('radioHint').hidden = true;
    $('pingBtn').disabled = false; $('describeBtn').disabled = false;
    $('conn').textContent = 'radio connected · waiting for the robot';
    if ($('modeSel').value === 'rylr') await rawWrite('AT\r\n');
    if ($('modeSel').value === 'espnow') { await new Promise((r) => setTimeout(r, 1500)); await rawWrite('#STATUS\n'); }  // opening the port resets the ESP32
    readLoop(port);
    enqueue('?');
  } catch (e) {
    if (e.name !== 'NotFoundError') notice('Could not open the radio: ' + esc(e.message));
  }
}
async function disconnectRadio() {
  const p = R.port; R.port = null;
  try { if (R.reader) await R.reader.cancel(); } catch (e) { /* ignore */ }
  try { R.writer.releaseLock(); } catch (e) { /* ignore */ }
  try { await p.close(); } catch (e) { /* ignore */ }
  $('connectBtn').textContent = 'Connect radio'; $('radioHint').hidden = false; $('pingBtn').disabled = true; $('describeBtn').disabled = true;
  $('conn').textContent = 'radio not connected';
}
async function readLoop(port) {
  const dec = new TextDecoder(); let buf = '';
  while (R.port === port && port.readable) {
    R.reader = port.readable.getReader();
    try {
      for (;;) {
        const { value, done } = await R.reader.read();
        if (done) break;
        buf += dec.decode(value, { stream: true });
        let i;
        while ((i = buf.indexOf('\n')) >= 0) { onLine(buf.slice(0, i)); buf = buf.slice(i + 1); }
        if (buf.length > 2048) buf = '';
      }
    } catch (e) { /* device unplugged or cancelled */ } finally { R.reader.releaseLock(); R.reader = null; }
  }
  if (R.port === port) { notice('The radio was disconnected.'); disconnectRadio(); }
}
async function rawWrite(text) { if (R.writer) await R.writer.write(new TextEncoder().encode(text)); }
// Commands the robot acknowledges (K ...) are sent again if no K arrives: the ESP-NOW link drops packets
// when the signal is weak. Q text is not repeated (a question would be asked twice).
const RETRY = { body: null, tries: 0, t: 0 };
function sendReliable(body, urgent) { RETRY.body = body; RETRY.tries = 1; RETRY.t = Date.now(); enqueue(body, urgent); }
setInterval(() => {
  if (!RETRY.body || !R.port || Date.now() - RETRY.t < 2500) return;
  if (RETRY.tries >= 4) { addMsg('chat', 'blocked', `No answer from the robot to "${RETRY.body}" after 4 tries: the radio link is weak. Move closer or check the robot's ESP32.`); RETRY.body = null; return; }
  RETRY.tries += 1; RETRY.t = Date.now(); enqueue(RETRY.body, true);
}, 500);
function enqueue(body, urgent) {
  const pin = $('pinIn').value.trim();
  const line = frame((pin ? pin + ' ' : '') + body);
  if (urgent) R.queue.unshift(line); else R.queue.push(line);
  if (R.queue.length > 10) R.queue.splice(10);
  pump();
}
async function pump() {
  if (R.pumping) return; R.pumping = true;
  try {
    while (R.queue.length && R.writer) {
      const gap = Math.max(0.05, Number($('gapIn').value) || 0.1) * 1000;
      const wait = R.lastTx + gap - Date.now();
      if (wait > 0) await new Promise((r) => setTimeout(r, wait));
      const line = R.queue.shift();
      if ($('modeSel').value === 'rylr') {
        const n = new TextEncoder().encode(line).length;
        await rawWrite(`AT+SEND=${Number($('addrIn').value) || 0},${n},${line}\r\n`);
      } else await rawWrite(line + '\n');
      R.lastTx = Date.now();
    }
  } finally { R.pumping = false; }
}
function onBridgeNotice(raw) {             // '#...' lines come from the ESP32 bridge itself, never from the robot
  const [tag, ...rest] = raw.slice(1).split(' '); const text = rest.join(' ');
  if (tag === 'RSSI') S.rssi = Number(text);
  else if (tag === 'LINK') S.link = text.startsWith('lost') ? 'lost' : 'ok';
  else if (tag === 'PAIRED') { S.pairedWith = text; notice(''); }
  else if (tag === 'READY' || tag === 'STATUS') S.bridge = text;
  else if (tag === 'ERR' && text.startsWith('not paired')) notice('Your ESP32 is not paired with the robot\'s ESP32 yet. Power both boards (same PAIR_KEY) and wait a few seconds.');
  renderLink();
}
let lastTextEl = null;                     // for '+' continuation packets
function onLine(raw) {
  raw = raw.trim(); if (!raw) return;
  if (raw[0] === '#') return onBridgeNotice(raw);
  let data = raw;
  if ($('modeSel').value === 'rylr') {
    if (!raw.startsWith('+RCV=')) return;          // +OK / +ERR replies of the module itself
    const p = raw.slice(5).split(',');
    if (p.length < 5) return;
    S.rssi = Number(p[p.length - 2]); data = p.slice(2, -2).join(',');
  }
  const body = unframe(data);
  if (!body) return;                               // corrupted or someone else's packet
  S.lastRx = Date.now();
  const type = body[0], text = body.slice(2);
  if (type === 'S') { S.status = parseStatus(body); S.statusAt = Date.now(); renderStatus(); }
  else if (type === 'C') lastTextEl = onCaption(text);
  else if (type === 'R') lastTextEl = addMsg('chat', 'bot', text);
  else if (type === 'A') lastTextEl = onAlert(text);
  else if (type === 'K') onAck(text);
  else if (type === 'P') askShow(text);
  else if (type === '+' && lastTextEl) appendText(lastTextEl, text);
  renderLink();
}

/* ------------------------------------------------------------ UI */
function addMsg(box, cls, text, t) {
  const log = $(box);
  if (log.firstElementChild && log.firstElementChild.classList.contains('muted')) log.innerHTML = '';
  const el = document.createElement('div'); el.className = 'msg ' + cls;
  el.innerHTML = `<span class="txt">${esc(text)}</span><time>${fmtT(t || Date.now())}</time>`;
  log.appendChild(el); while (log.children.length > 60) log.removeChild(log.firstChild);
  log.scrollTop = log.scrollHeight; return el;
}
let pendingMsg = null, stopRetry = null;
function sendCommand(text, typed) {      // typed = true only for the command box, and only when really typed
  text = (text || '').trim().replace(/\s+/g, ' ').slice(0, 170);
  if (!text) return;
  if (!R.port) { addMsg('chat', 'blocked', `"${text}" not sent: connect the radio first.`); return; }
  if (/master\s*-?\s*lock/i.test(text)) {     // the MASTER LOCK: typed only, never by voice
    $('cmdText').value = '';
    const m = text.match(/^master\s*-?\s*lock\s+(on|off)$/i);
    if (!typed) { addMsg('chat', 'blocked', 'The master lock cannot be changed by voice. Type "master lock on" or "master lock off".'); return; }
    if (!m) { addMsg('chat', 'blocked', 'Type exactly "master lock on" or "master lock off".'); return; }
    sendAction('L ' + m[1].toUpperCase(), 'master lock ' + m[1].toLowerCase());
    return;
  }
  if (/^(stop|halt|freeze|abort)\b/i.test(text)) return sendStop();
  const dv = driveWord(text);
  if (dv) { $('cmdText').value = ''; return drive(dv); }
  const yn = yesNo(text);
  if (yn && (!$('askCard').hidden || text.split(' ').length <= 3)) { $('cmdText').value = ''; return answerExplore(yn === 'yes'); }   // answer to the explore question (a bare "yes" also after the card closed)
  if (/^(please )?(start|begin) (exploring|exploration|to explore)\b|^explore( the area)?( now)?$|^(continue|resume|go on|carry on|keep going)\b/i.test(text)) { $('cmdText').value = ''; return answerExplore(true); }
  pendingMsg = addMsg('chat', 'me', text + ' · sending…');
  pendingMsg.dataset.text = text;
  enqueue('Q ' + text);
  $('cmdText').value = '';
}
function driveWord(t) {                  // 'F' | 'B' | 'L' | 'R' | null; same words as the robot's DRIVE_RE
  const m = t.toLowerCase().replace(/[.!]+$/, '').trim().match(/^(please )?(go |move |drive |turn |rotate )?(forward|forwards|ahead|straight|back|backward|backwards|reverse|left|right)( please)?$/);
  if (!m) return null;
  return { forward: 'F', forwards: 'F', ahead: 'F', straight: 'F', back: 'B', backward: 'B', backwards: 'B', reverse: 'B', left: 'L', right: 'R' }[m[3]];
}
function drive(d) {
  if (d === 'S') return sendStop();
  sendAction('V ' + d, 'drive ' + { F: 'forward', B: 'back', L: 'left', R: 'right' }[d]);
}
function sendAction(body, label) {        // a button that sends a radio command; the robot's K reply ticks it
  if (!R.port) { notice('Connect the radio first: this travels over the ESP-NOW link.'); return false; }
  pendingMsg = addMsg('chat', 'me', label + ' · sending…');
  pendingMsg.dataset.text = label;
  sendReliable(body);
  return true;
}
function sendStop() {
  if (!R.port) { notice('Connect the radio first: STOP travels over the radio link.'); return; }
  enqueue('X', true);
  addMsg('chat', 'me', 'STOP · sending…');
  clearInterval(stopRetry);
  let n = 0;                                 // STOP matters most: repeat every 1.5 s (up to 5 times) until acknowledged
  stopRetry = setInterval(() => {
    if (++n > 5 || !R.port) { clearInterval(stopRetry); stopRetry = null;
      if (n > 5) addMsg('chat', 'blocked', 'STOP not acknowledged by the robot: the radio link may be down. The robot locks itself when it hears nothing for 8 s.'); return; }
    enqueue('X', true);
  }, 1500);
}
// which K answer belongs to which retried command (a K for another command must not cancel its retries)
const ACK_FOR = { V: /^drive|master lock/, M: /^mode/, E: /^(explore|not yet)/, W: /^memory/, L: /^master/, Z: /^map/, O: /^nodes/ };
function onAck(text) {
  const [ok, ...rest] = text.split(' '); const what = rest.join(' ');
  if (RETRY.body) { const re = ACK_FOR[RETRY.body[0]]; if (!re || re.test(what) || ok === 'no') RETRY.body = null; }
  if (what === 'stop') { clearInterval(stopRetry); stopRetry = null; addMsg('chat', 'bot', 'Stop received.'); return; }
  if (what === 'describe') return;
  if (/^nodes/.test(what)) return onNodesAck(ok, what);
  if (what === 'explore' || what === 'not yet') return;
  if (pendingMsg) {
    const t = pendingMsg.dataset.text;
    if (ok === 'ok') pendingMsg.innerHTML = esc(t) + ` ✓<time>${fmtT(Date.now())}</time>`;
    else { pendingMsg.className = 'msg blocked'; pendingMsg.innerHTML = `"${esc(t)}" refused by the robot: ${esc(what)}<time>${fmtT(Date.now())}</time>`; }
    pendingMsg = null;
  }
}
function appendText(els, more) {           // add a continuation packet to the text node(s) of the last message
  for (const el of [].concat(els)) { const t = el.querySelector('span.txt'); if (t) t.textContent += ' ' + more; }
}
function onCaption(text) {
  const body = `<span class="txt">${esc(text)}</span><time>${fmtT(Date.now())}</time>`;
  $('caption').innerHTML = body;
  const el = document.createElement('div'); el.className = 'msg'; el.innerHTML = body;
  $('captions').prepend(el); while ($('captions').children.length > 8) $('captions').removeChild($('captions').lastChild);
  return [$('caption'), el];
}
function onAlert(text) {
  const lvl = { I: 'INFO', W: 'WARNING', C: 'CRITICAL' }[text[0]] || 'INFO';
  const box = $('alerts');
  if (box.firstElementChild && box.firstElementChild.classList.contains('muted')) box.innerHTML = '';
  const el = document.createElement('div'); el.className = 'alert ' + lvl;
  el.innerHTML = `<time>${fmtT(Date.now())}</time><b>${lvl}</b><br><span class="txt">${esc(text.slice(2))}</span>`;
  box.prepend(el); while (box.children.length > 40) box.removeChild(box.lastChild);
  return el;
}
const pill = (cls, t) => `<span class="pill ${cls}">${esc(t)}</span>`;
function renderStatus() {
  const s = S.status; if (!s) return;
  const lb = $('lockBadge');
  lb.textContent = s.locked ? 'MOTORS LOCKED' : 'MOTORS RELEASED'; lb.className = 'badge' + (s.locked ? '' : ' warn');
  lb.title = s.locked ? 'Scout cannot drive' : 'Scout may drive. Press STOP or say "stop" to lock the motors.';
  const mb = $('masterBadge');
  mb.textContent = s.master === undefined ? 'MASTER ?' : s.master ? 'MASTER LOCK ON' : 'MASTER LOCK OFF';
  mb.className = 'badge' + (s.master === false ? ' soft' : '');
  mb.title = s.master ? 'Motors stay locked whatever you answer. Type "master lock off" to allow driving.'
    : 'Yes / continue release the motors; STOP locks them. Type "master lock on" to lock them for good.';
  const sb = $('safetyBadge');
  sb.textContent = 'SAFETY ' + (s.safety || '?'); sb.className = 'badge ' + (s.safety === 'OK' ? 'ok' : s.safety === 'STOP' ? '' : 'warn');
  $('modeBadge').textContent = s.mode || 'MODE ?';
  $('modeHuman').setAttribute('aria-pressed', String(s.mode === 'HUMAN MONITORING'));
  $('modeAuto').setAttribute('aria-pressed', String(s.mode === 'AUTONOMOUS'));
  $('modeAuto').title = s.master ? 'Master lock ON: switches mode, but the motors stay locked'
    : 'Scout picks its own goals (also releases the brakes; STOP locks them)';
  renderExplore(); netFromStatus();
  const p = s.pose;
  $('kv').innerHTML = [
    ['Pose', p ? `x ${p[0].toFixed(2)} m, y ${p[1].toFixed(2)} m, ${p[2].toFixed(0)}° <span class="muted">(odom)</span>` : '<span class="muted">unknown</span>'],
    ['Speed', s.v !== undefined ? `${s.v.toFixed(2)} m/s` : '—'],
    ['Motion gate', pill(s.gate === 'FORWARDING' ? 'warn' : s.gate === 'UNKNOWN' ? 'off' : 'bad', s.gate || '?')],
    ['Master lock', s.master === undefined ? '?' : s.master ? pill('bad', 'ON: motors stay locked (type "master lock off")') : pill('ok', 'off: yes / continue release the motors')],
    ['Motors', s.locked ? pill('bad', 'locked: Scout cannot drive') : pill('warn', 'released: Scout may drive (STOP locks)')],
    ['Safety', pill(s.safety === 'OK' ? 'ok' : s.safety === 'STOP' ? 'bad' : 'off', s.safety || '?')],
    ['Mode', esc(s.mode || '?')],
    ['Exploring', pill(s.explore === 'APPROVED' ? (s.locked ? 'warn' : 'ok') : 'off',
      { APPROVED: s.locked ? 'approved (motors locked on the robot)' : 'approved, motors released', WAITING: 'waiting for your answer',
        NOT_YET: 'not yet', NOT_READY: 'robot starting up' }[s.explore] || '?')],
    ['Map server', s.net && s.net.length ? esc(s.net.join(', ')) : '<span class="muted">none (no network)</span>'],
  ].map(([k, v]) => `<dt>${k}</dt><dd>${v}</dd>`).join('');
}
function renderLink() {
  if (!R.port) return;
  const a = S.lastRx ? Math.round((Date.now() - S.lastRx) / 1000) : null;
  $('conn').textContent = (a === null ? 'radio connected · nothing heard from the robot yet' : `robot heard ${a} s ago`)
    + (S.rssi !== null && Number.isFinite(S.rssi) ? ` · signal ${S.rssi} dBm` : '') + (S.link === 'lost' ? ' · link lost' : '');
  $('statusAge').textContent = S.statusAt ? `status ${Math.round((Date.now() - S.statusAt) / 1000)} s old` : '';
  $('linkInfo').textContent = a !== null && a > 45 ? 'robot silent: out of range or off?'
    : S.pairedWith ? 'paired with ' + S.pairedWith : '';
}
setInterval(renderLink, 1000);

/* ------------------------------------------------------------ explore question (asked by the robot at boot) */
const ASK = { spokenAt: 0, listening: false };
function yesNo(t) {
  t = t.toLowerCase().replace(/[^a-z ]/g, ' ').trim();
  if (/^(yes|yeah|yep|yup|sure|ok|okay|go|go ahead|start|start exploring|do it|affirmative|continue|resume)\b/.test(t)) return 'yes';
  if (/^(no|nope|not yet|wait|later|don t|do not|negative|cancel)\b/.test(t)) return 'no';
  return null;
}
function askShow(text) {
  $('askText').textContent = text || 'Scout is ready. Start exploring the area now?';
  const first = $('askCard').hidden;
  $('askCard').hidden = false;
  const s = S.status || {};
  $('askLock').textContent = s.locked === false ? '' : '"Start" releases the motors so Scout can drive (only if the robot is armed). STOP, or saying "stop", locks them again.';
  if (first) { addMsg('chat', 'bot', $('askText').textContent); if (document.hidden) document.title = '❓ Scout is asking'; }
  if ($('askSpeak').checked && 'speechSynthesis' in window && Date.now() - ASK.spokenAt > 60000) {
    ASK.spokenAt = Date.now();
    const u = new SpeechSynthesisUtterance($('askText').textContent + ' Say yes or no.');
    u.lang = $('langSel').value; speechSynthesis.cancel(); speechSynthesis.speak(u);
  }
}
function askHide() { $('askCard').hidden = true; document.title = 'Scout operator'; askStopVoice(); }
function answerExplore(yes) {
  if (!R.port) { notice('Connect the radio first: the answer travels over the radio link.'); return; }
  sendReliable('E ' + (yes ? 'Y' : 'N'), true);
  addMsg('chat', 'me', yes ? ((S.status || {}).explore === 'NOT_YET' ? 'Continue' : 'Start exploring') : 'Not yet');
  askHide();
}
async function askVoice() {
  if (ASK.listening) return askStopVoice();
  const btn = $('askVoice');
  if (typeof pttDown !== 'function' || $('ptt').disabled) { $('askHint').textContent = 'Voice is not available on this page; use the buttons.'; return; }
  ASK.listening = true; btn.classList.add('listening'); btn.textContent = '🎤 Listening… say yes or no';
  $('autoSendWas').value = $('autoSend').checked ? '1' : ''; $('autoSend').checked = true;   // pttUp -> sendCommand -> yesNo
  await pttDown();
  ASK.timer = setTimeout(askStopVoice, 4000);
}
async function askStopVoice() {
  if (!ASK.listening) return;
  ASK.listening = false; clearTimeout(ASK.timer);
  const btn = $('askVoice'); btn.classList.remove('listening'); btn.textContent = '🎤 Answer by voice';
  if (typeof pttUp === 'function') await pttUp();
  $('autoSend').checked = !!$('autoSendWas').value;
  if (!$('askCard').hidden) $('askHint').textContent = 'Did not catch a yes or no. Try again or use the buttons.';
}
function renderExplore() {
  const e = (S.status || {}).explore;
  if (e === 'WAITING') askShow($('askText').textContent);
  else if (!$('askCard').hidden && e && e !== 'WAITING') askHide();
  $('exploreBtn').hidden = !(e === 'NOT_YET');
  $('exploreBtn').textContent = 'Continue';
  if (!$('askCard').hidden) $('askLock').textContent = (S.status || {}).locked === false ? ''
    : '"Start" releases the motors so Scout can drive (only if the robot is armed). STOP, or saying "stop", locks them again.';
}

/* ------------------------------------------------------------ map + depth view (testing, needs a network to the robot)
   The robot reports where its map server answers (status token N). This page only shows the view when it can
   actually load from there; on a radio-only link (no Wi-Fi) the card stays hidden. */
const V = { base: null, probing: false, lastProbe: 0 };
function viewCandidates() {
  const out = [], net = (S.status && S.status.net) || [];
  for (const ip of net) out.push(`https://${ip}:8443`, `http://${ip}:8080`);
  if (!S.status || !R.port || net.length) {      // the configured URL too, unless the robot says it has no network
    try { const u = new URL($('mapUrlIn').value); out.push(u.origin); } catch (e) { /* bad URL */ }
  }
  return [...new Set(out)];
}
async function localFetch(url, ms) {
  const opts = { cache: 'no-store', mode: 'cors', signal: AbortSignal.timeout(ms || 2500) };
  try { return await fetch(url, { ...opts, targetAddressSpace: 'local' }); }   // Chrome Local Network Access
  catch (e) { if (e.name === 'TypeError' && /enum|targetAddressSpace|AddressSpace/i.test(e.message)) return fetch(url, opts); throw e; }
}
async function viewProbe(force) {
  if (V.probing || (!force && Date.now() - V.lastProbe < 15000)) return;
  V.probing = true; V.lastProbe = Date.now();
  try {
    const cands = viewCandidates();
    if (!cands.length) return viewOff(S.status && S.status.net && !S.status.net.length ? 'none' : '');
    if (V.base && cands.includes(V.base)) return;                     // still fine (the refresh loop checks it)
    for (const base of cands) {
      try { const r = await localFetch(base + '/api/ping'); if (r.ok) return viewOn(base); } catch (e) { /* next */ }
    }
    viewOff('unreachable', cands);
  } finally { V.probing = false; }
}
function viewOn(base) {
  V.base = base;
  $('viewCard').hidden = false; $('viewSrc').textContent = 'from ' + new URL(base).host;
  $('mapLink').href = base + '/'; $('mapLink').hidden = false;
  $('netInfo').textContent = '';
  if (typeof WV !== 'undefined') WV.start(base);
}
function viewOff(why, cands) {
  V.base = null; if (typeof WV !== 'undefined') WV.stop();
  $('viewCard').hidden = true; $('mapLink').hidden = true;
  let net = (S.status && S.status.net) || [];
  if (!net.length && !S.status) { try { net = [new URL($('mapUrlIn').value).hostname]; } catch (e) { /* bad URL */ } }
  $('netInfo').innerHTML = why === 'unreachable' && net.length
    ? `The robot's map server is on ${esc(net.join(', '))}, but this browser can't reach it (another network, or its certificate not accepted yet: open <a href="https://${esc(net[0])}:8443/" target="_blank" rel="noopener">https://${esc(net[0])}:8443</a> once).`
    : '';
}
function netFromStatus() {
  const net = (S.status && S.status.net) || [];
  if (S.status && R.port && !net.length) { if (V.base || !$('viewCard').hidden) viewOff('none'); return; }
  if (V.base && !viewCandidates().includes(V.base)) viewOff('');
  viewProbe(!V.base && Date.now() - V.lastProbe > 3000);
}
setInterval(() => viewProbe(false), 5000);
setInterval(() => { if (R.port && R.writer && !R.queue.length) enqueue('H'); }, 3000);   // heartbeat: lost link = locked

/* ------------------------------------------------------------ wiring */
$('connectBtn').addEventListener('click', connectRadio);
$('pingBtn').addEventListener('click', () => enqueue('?'));
$('askYes').addEventListener('click', () => answerExplore(true));
$('askNo').addEventListener('click', () => answerExplore(false));
$('askVoice').addEventListener('click', askVoice);
$('exploreBtn').addEventListener('click', () => answerExplore(true));
$('modeHuman').addEventListener('click', () => sendAction('M H', 'Switch to human monitoring mode'));
$('modeAuto').addEventListener('click', () => sendAction('M A', 'Switch to autonomous mode'));
document.querySelectorAll('[data-drive]').forEach((b) => b.addEventListener('click', () => drive(b.dataset.drive)));
$('clearMemBtn').addEventListener('click', () => {
  if (!R.port) { notice('Connect the radio first: Clear memory is sent over the ESP-NOW link.'); return; }
  $('memDlg').returnValue = ''; $('memDlg').showModal();
});
$('memYes').addEventListener('click', (e) => { e.preventDefault(); $('memDlg').close(); sendAction('W CLEAR', 'Clear memory'); });
$('memNo').addEventListener('click', (e) => { e.preventDefault(); $('memDlg').close(); });
$('resetMapBtn').addEventListener('click', () => {
  if (!R.port) { notice('Connect the radio first: Reset map is sent over the ESP-NOW link.'); return; }
  $('resetDlg').returnValue = ''; $('resetDlg').showModal();
});
$('resetYes').addEventListener('click', (e) => { e.preventDefault(); $('resetDlg').close(); sendAction('Z RESET', 'Reset the map'); });
$('resetNo').addEventListener('click', (e) => { e.preventDefault(); $('resetDlg').close(); });
// Top-right STOP (5 Dec 2026): motors locked at once (X, retried until acknowledged), then the robot stops all
// nodes safely (O NODES: stack.sh down, rtabmap saves its map) and the site closes its radio link once the robot
// reports "nodes stopped". Voice "stop" and the drive pad's Stop still lock the motors only.
let nodesStop = null;
function stopAll() {
  sendStop();
  if (!R.port) return;
  clearTimeout(nodesStop);
  setTimeout(() => { if (R.port) { sendReliable('O NODES'); addMsg('chat', 'me', 'Stop all nodes · sending…'); } }, 300);
  nodesStop = setTimeout(() => { nodesStop = null; addMsg('chat', 'blocked', 'No "nodes stopped" answer within 3 minutes: the radio stays connected. Check the robot.'); }, 180000);
}
function onNodesAck(ok, what) {
  if (what === 'nodes stopping') { addMsg('chat', 'bot', 'Stopping all nodes (saving the map first)…'); return; }
  clearTimeout(nodesStop); nodesStop = null;
  if (ok === 'ok') { addMsg('chat', 'bot', 'All nodes stopped safely. Closing the radio link.'); setTimeout(disconnectRadio, 500); }
  else addMsg('chat', 'blocked', 'Nodes not stopped: ' + what.replace(/^nodes:?\s*/, ''));
}
$('stopBtn').addEventListener('click', stopAll);
$('describeBtn').addEventListener('click', () => { enqueue('D'); $('describeBtn').textContent = 'Asked…'; setTimeout(() => { $('describeBtn').textContent = 'Describe now'; }, 3000); });
$('cmdText').addEventListener('input', (e) => { if (e.isTrusted && e.inputType) delete $('cmdText').dataset.voice; });
$('cmdForm').addEventListener('submit', (e) => { e.preventDefault(); sendCommand($('cmdText').value, !$('cmdText').dataset.voice); delete $('cmdText').dataset.voice; });
document.querySelectorAll('.chip').forEach((b) => b.addEventListener('click', () => sendCommand(b.dataset.cmd)));
$('clearAlerts').addEventListener('click', () => { $('alerts').innerHTML = '<span class="muted">No alerts.</span>'; });
for (const [id, key] of [['baudSel', 'baud'], ['modeSel', 'mode'], ['addrIn', 'addr'], ['pinIn', 'pin'], ['gapIn', 'gap'], ['mapUrlIn', 'mapUrl']]) {
  const el = $(id); const v = LS(key, null); if (v !== null) el.value = v;
  el.addEventListener('change', () => { setLS(key, el.value); if (key === 'mapUrl') { V.base = null; viewProbe(true); } });
}
{ const h = document.createElement('input'); h.type = 'hidden'; h.id = 'autoSendWas'; document.body.appendChild(h); }
viewProbe(true);
if (!('serial' in navigator)) notice('To reach the robot, open this page in <b>Chrome or Edge</b> on a computer with the ESP32 radio plugged in (Web Serial). Other browsers can only view it.');
if ('serviceWorker' in navigator) navigator.serviceWorker.register('sw.js').catch(() => {});
window.addEventListener('load', () => sttSetup());   // stt.js loads after this file

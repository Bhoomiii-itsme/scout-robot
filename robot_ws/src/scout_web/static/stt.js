/* Push-to-talk speech-to-text, shared by the robot console and the LoRa operator site.
   Needs in the page: $(), S (S.state.config.https_port optional), sendCommand(text), and the elements
   #ptt #pttLabel #pttHint #cmdText #autoSend #engineSel #langSel #installLocal #sttNote #sttEngine. */
'use strict';
/* ------------------------------------------------------------ speech to text (runs in this browser, never on the robot) */
const STT = { engines: {}, current: null, active: false, finalText: '', voskModel: null, voskRec: null, audio: null };
const SR = window.SpeechRecognition || window.webkitSpeechRecognition;

STT.engines.web = {
  name: 'Browser speech (Chrome/Edge/Safari)',
  ok: () => !!SR,
  async start() {
    const r = new SR();
    r.lang = $('langSel').value; r.interimResults = true; r.continuous = true; r.maxAlternatives = 1;
    if ('processLocally' in r && STT.localReady) r.processLocally = true;
    r.onresult = (e) => {
      let fin = '', interim = '';
      for (let i = 0; i < e.results.length; i++) { (e.results[i].isFinal ? (fin += e.results[i][0].transcript) : (interim += e.results[i][0].transcript)); }
      STT.finalText = (fin + ' ' + interim).trim();
      $('cmdText').value = STT.finalText; $('cmdText').dataset.voice = '1';
    };
    r.onerror = (e) => {
      const why = { 'network': 'needs internet on this device (or the offline voice download)', 'not-allowed': 'microphone permission was refused', 'no-speech': 'heard nothing', 'language-not-supported': 'offline voice not installed for this language' }[e.error] || e.error;
      $('pttHint').textContent = 'Voice: ' + why;
    };
    r.onend = () => { if (STT.rec === r) STT.done && STT.done(); };
    STT.rec = r; r.start();
  },
  stop() { return new Promise((res) => { STT.done = () => { STT.done = null; res(); }; try { STT.rec.stop(); } catch (e) { res(); } setTimeout(() => { if (STT.done) STT.done(); }, 1500); }); },
};

STT.engines.vosk = {
  name: 'Offline (Vosk, served by the robot)',
  ok: () => !!STT.voskAvailable,
  async start() {
    if (!window.Vosk) await new Promise((res, rej) => { const s = document.createElement('script'); s.src = 'vosk/vosk.js'; s.onload = res; s.onerror = rej; document.head.appendChild(s); });
    if (!STT.voskModel) { $('pttHint').textContent = 'Loading offline voice model (first time only)…'; STT.voskModel = await loadVoskModel(); }
    const stream = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: true, noiseSuppression: true, channelCount: 1 } });
    const ac = new AudioContext();
    if (ac.state === 'suspended') { try { await ac.resume(); } catch (e) { /* ignore */ } }
    const rec = new STT.voskModel.KaldiRecognizer(ac.sampleRate, VOSK_GRAMMAR);
    let fin = '';
    rec.on('result', (m) => { const r = dropUnk(m.result.text || ''); if (r) { fin = (fin + ' ' + r).trim(); STT.finalText = fin; $('cmdText').value = fin; $('cmdText').dataset.voice = '1'; } });
    rec.on('partialresult', (m) => { if (m.result.partial) $('cmdText').value = (fin + ' ' + dropUnk(m.result.partial)).trim(); $('cmdText').dataset.voice = '1'; });
    const src = ac.createMediaStreamSource(stream), node = ac.createScriptProcessor(4096, 1, 1);
    node.onaudioprocess = (ev) => { try { rec.acceptWaveform(ev.inputBuffer); } catch (e) { /* ignore */ } };
    src.connect(node); node.connect(ac.destination);
    STT.audio = { stream, ac, rec, node };
    $('pttHint').textContent = 'Listening (offline)…';
  },
  async stop() {
    const a = STT.audio; if (!a) return;
    await new Promise((r) => setTimeout(r, 350));
    try { a.rec.retrieveFinalResult(); } catch (e) { /* older builds */ }
    await new Promise((r) => setTimeout(r, 400));
    a.node.disconnect(); a.stream.getTracks().forEach((t) => t.stop()); a.ac.close(); try { a.rec.remove(); } catch (e) { /* ignore */ }
    STT.audio = null;
    if (!STT.finalText) STT.finalText = $('cmdText').value.trim();
  },
};

async function sttSetup() {
  const secure = window.isSecureContext;
  // The Vosk files ship with the site; a missing file shows up as an error when the button is pressed.
  STT.voskAvailable = true;
  const sel = $('engineSel'); sel.innerHTML = '';
  for (const [k, e] of Object.entries(STT.engines)) if (e.ok()) { const o = document.createElement('option'); o.value = k; o.textContent = e.name; sel.appendChild(o); }
  const saved = localStorage.getItem('scoutStt');
  if (saved && [...sel.options].some((o) => o.value === saved)) sel.value = saved;
  else if (STT.voskAvailable) sel.value = 'vosk';
  sel.onchange = () => { localStorage.setItem('scoutStt', sel.value); sttLabel(); };
  $('langSel').value = localStorage.getItem('scoutLang') || 'en-US';
  $('langSel').onchange = () => { localStorage.setItem('scoutLang', $('langSel').value); checkLocal(); };
  const notes = [];
  if (!secure) {
    $('ptt').disabled = true;
    const httpsUrl = `https://${location.hostname}:${(S.state.config || {}).https_port || 8443}/`;
    $('pttHint').innerHTML = `Voice needs a secure page: open <a href="${httpsUrl}">${httpsUrl}</a> (accept the robot's certificate once). Typing works here.`;
  } else if (!sel.options.length) {
    $('ptt').disabled = true; $('pttHint').textContent = 'This browser has no speech engine. Use Chrome or Edge, or install the offline Vosk files on the robot.';
  }
  if (SR) notes.push('Browser speech normally sends audio to the browser maker\'s servers, so it needs internet on this device unless the offline voice is installed.');
  if (!STT.voskAvailable) notes.push('Offline Vosk engine files are missing (see vosk/README.txt).');
  $('sttNote').textContent = notes.join(' ');
  sttLabel(); checkLocal();
}
function sttLabel() { const e = STT.engines[$('engineSel').value]; $('sttEngine').textContent = e ? (e === STT.engines.vosk ? 'offline voice' : STT.localReady ? 'on-device voice' : 'browser voice') : ''; }
async function checkLocal() {
  STT.localReady = false;
  if (!SR || typeof SR.available !== 'function') return sttLabel();
  try {
    const st = await SR.available({ langs: [$('langSel').value], processLocally: true });
    STT.localReady = st === 'available';
    $('installLocal').hidden = !(st === 'downloadable');
    $('installLocal').onclick = async () => { $('installLocal').textContent = 'Downloading…'; try { await SR.install({ langs: [$('langSel').value], processLocally: true }); } catch (e) { /* ignore */ } checkLocal(); };
  } catch (e) { /* older API */ }
  sttLabel();
}

async function pttDown(e) {
  if (e) e.preventDefault();
  if (STT.active || $('ptt').disabled) return;
  const eng = STT.engines[$('engineSel').value]; if (!eng) return;
  STT.active = true; STT.finalText = ''; STT.engine = eng;
  $('ptt').classList.add('live'); $('pttLabel').textContent = 'Listening… release to stop';
  $('pttHint').textContent = '';
  try { await eng.start(); } catch (err) { $('pttHint').textContent = 'Voice error: ' + (err.message || err); STT.active = false; $('ptt').classList.remove('live'); $('pttLabel').textContent = 'Hold to talk'; }
}
async function pttUp(e) {
  if (e) e.preventDefault();
  if (!STT.active) return;
  $('ptt').classList.remove('live'); $('pttLabel').textContent = 'Hold to talk';
  try { await STT.engine.stop(); } catch (err) { /* ignore */ }
  STT.active = false;
  const text = (STT.finalText || $('cmdText').value).trim();
  if (!text) { if (!$('pttHint').textContent) $('pttHint').textContent = 'Heard nothing. Hold the button while you speak.'; return; }
  $('pttHint').textContent = `Heard: "${text}"`;
  if ($('autoSend').checked) sendCommand(text); else $('cmdText').focus();
}
$('ptt').addEventListener('pointerdown', pttDown);
$('ptt').addEventListener('pointerup', pttUp);
$('ptt').addEventListener('pointerleave', (e) => { if (STT.active && e.pointerType === 'mouse') pttUp(e); });
$('ptt').addEventListener('pointercancel', pttUp);
$('ptt').addEventListener('contextmenu', (e) => e.preventDefault());
const typing = () => ['INPUT', 'SELECT', 'TEXTAREA'].includes(document.activeElement.tagName);
document.addEventListener('keydown', (e) => { if (e.code === 'Space' && !e.repeat && !typing()) pttDown(e); });
document.addEventListener('keyup', (e) => { if (e.code === 'Space' && !typing()) pttUp(e); });


/* ------------------------------------------------------------ always-on listening (operator site only)
   Uses the offline Vosk model in this browser (no audio leaves the computer). Each finished phrase is checked:
     "stop" anywhere              -> STOP at once (no wake word needed)
     "Scout, <command>"           -> sent like a typed command (includes "Scout, continue" / "Scout, start exploring")
     "yes" / "no" alone           -> only while Scout's question card is showing
   Anything else is ignored, so normal talk in the room does not become a command. */
const LISTEN = { on: false, audio: null, rec: null };
// Command vocabulary (5 Dec 2026). With an open vocabulary the small offline model turned room talk into
// "commands" ("java beach mammoth on accommodating"). Limited to these words (+ [unk] for anything else),
// Vosk can only hear Scout's commands; a phrase that is mostly [unk] is ignored by always-on listening.
const VOSK_WORDS = ('scout scott hey okay ok stop halt freeze cancel go to the a an my that this nearest move navigate head drive ' +
  'walk check investigate towards toward forward forwards back backward backwards ahead straight reverse left right turn ' +
  'what do you see can did observe notice describe look around scan take is are where any have seen hazards hazard ' +
  'dangers alerts status report safe autonomous autonomy auto mode human manual monitoring control switch explore ' +
  'exploring start continue yes no not yet please now door doors chair chairs person people table bed tv couch sofa ' +
  'bottle cup laptop backpack bag suitcase plant window stairs wall kitchen sink toilet refrigerator book clock ' +
  'keyboard phone mouse oven microwave bench dog cat ladder fire smoke there here me it zero one two three four five ' +
  'six seven eight nine point minus and comma describe').split(' ');
const VOSK_GRAMMAR = JSON.stringify([...new Set(VOSK_WORDS)].concat(['[unk]']));
function unkShare(t) { const w = t.split(/\s+/).filter(Boolean); return w.length ? w.filter((x) => x === '[unk]').length / w.length : 1; }
function dropUnk(t) { return t.replace(/\[unk\]/g, ' ').replace(/\s+/g, ' ').trim(); }
// The model is fetched inside Vosk's Web Worker, which cannot resolve a relative URL (it 404s and the promise
// never settles): give it the absolute URL, and stop waiting after 2 minutes.
function loadVoskModel() {
  const url = new URL('vosk/model.tar.gz', document.baseURI).href;
  return Promise.race([Vosk.createModel(url),
    new Promise((_, rej) => setTimeout(() => rej(new Error('the voice model did not load in 2 minutes (' + url + ')')), 120000))]);
}
const WAKE = /^(hey |ok |okay )?(scout|scott|scoot|scouts|skout|scald)\b[ ,.!]*/i;
async function listenStart() {
  const hint = $('listenHint');
  if (LISTEN.on || LISTEN.starting) return;
  LISTEN.starting = true; listenUi('starting');
  try {
    if (!window.Vosk) await new Promise((res, rej) => { const s = document.createElement('script'); s.src = 'vosk/vosk.js'; s.onload = res; s.onerror = () => rej(new Error('vosk/vosk.js did not load')); document.head.appendChild(s); });
    if (!STT.voskModel) { hint.textContent = 'Loading the offline voice model (first time: ~40 MB)…'; STT.voskModel = await loadVoskModel(); }
    const stream = await navigator.mediaDevices.getUserMedia({ audio: { echoCancellation: true, noiseSuppression: true, channelCount: 1 } });
    const ac = new AudioContext();
    if (ac.state === 'suspended') { try { await ac.resume(); } catch (e) { /* ignore */ } }
    const rec = new STT.voskModel.KaldiRecognizer(ac.sampleRate, VOSK_GRAMMAR);
    rec.on('result', (m) => {
      const raw = (m.result.text || '').trim(); if (!raw) return;
      if (unkShare(raw) > 0.4) { hint.textContent = `Heard talk that is not a command: ignored`; return; }
      const t = dropUnk(raw); if (t) onHeard(t);
    });
    rec.on('partialresult', (m) => { if (m.result.partial) hint.textContent = 'Hearing: "' + dropUnk(m.result.partial) + '"'; });
    const src = ac.createMediaStreamSource(stream), node = ac.createScriptProcessor(4096, 1, 1);
    node.onaudioprocess = (ev) => {
      const d = ev.inputBuffer.getChannelData(0); let sum = 0; for (let i = 0; i < d.length; i += 8) sum += d[i] * d[i];
      $('micLevel').style.width = Math.min(100, Math.sqrt(sum / (d.length / 8)) * 400) + '%';
      try { rec.acceptWaveform(ev.inputBuffer); } catch (e) { /* ignore */ }
    };
    src.connect(node); node.connect(ac.destination);
    const track = stream.getAudioTracks()[0];
    LISTEN.audio = { stream, ac, node, rec }; LISTEN.on = true;
    track.onended = () => { listenStop(); hint.textContent = 'The microphone was disconnected.'; };
    listenUi('on');
    hint.textContent = `Listening with "${track.label || 'microphone'}". Just say the command (no "Scout" needed), e.g. "autonomous", "forward", "what do you see"; "stop" always works.`;
    localStorage.setItem('scoutOp.listen', '1');
  } catch (e) {
    const why = e.name === 'NotAllowedError' ? 'Chrome blocked the microphone: click the 🔒/mic icon in the address bar and allow it, then try again.'
      : e.name === 'NotFoundError' ? 'No microphone found. Plug one in or check Ubuntu Settings → Sound → Input.'
        : 'Voice error: ' + (e.message || e);
    hint.textContent = why; listenStop(true);
  } finally { LISTEN.starting = false; }
}
function listenUi(state) {          // 'on' | 'off' | 'starting'
  const st = $('listenState'), on = $('listenBtn'), off = $('listenOffBtn');
  if (st) { st.textContent = 'Always-on listening: ' + { on: 'ON', off: 'OFF', starting: 'starting…' }[state];
    st.className = 'pill ' + (state === 'on' ? 'ok' : state === 'starting' ? 'warn' : 'off'); }
  on.setAttribute('aria-pressed', String(state === 'on'));
  if (off) { on.hidden = state !== 'off'; off.hidden = state === 'off'; on.textContent = '🎤 Turn ON always-on listening'; }
  else on.textContent = state === 'on' ? '🎤 Listening… (click to stop)' : '🎤 Start always-on listening';
}
function listenStop(keepPref) {
  const a = LISTEN.audio; LISTEN.audio = null; LISTEN.on = false;
  if (a) { try { a.node.disconnect(); a.stream.getTracks().forEach((t) => t.stop()); a.ac.close(); a.rec.remove(); } catch (e) { /* ignore */ } }
  listenUi('off');
  $('micLevel').style.width = '0';
  if (!keepPref) localStorage.removeItem('scoutOp.listen');
}
function onHeard(t) {             // no wake word needed: every phrase is a command ("Scout, …" still works)
  const hint = $('listenHint');
  if (/\b(stop|halt|freeze)\b/i.test(t)) { hint.textContent = `Heard "${t}": STOP`; sendStop(); return; }
  const m = t.match(WAKE);
  const cmd = (m ? t.slice(m[0].length) : t).trim();
  if (!cmd) return;
  const dv = typeof driveWord === 'function' ? driveWord(cmd) : null;
  if (dv) { hint.textContent = `Heard "${t}": drive`; drive(dv); return; }
  const yn = typeof yesNo === 'function' ? yesNo(cmd) : null;
  if (yn && cmd.split(' ').length <= 4) { hint.textContent = `Heard "${t}": ${yn}`; answerExplore(yn === 'yes'); return; }
  const one = cmd.toLowerCase().replace(/[.!?]+$/, '');
  if (/^(autonomous|autonomy|auto)( mode)?$/.test(one)) { hint.textContent = `Heard "${t}": autonomous mode`; sendCommand('switch to autonomous mode'); return; }
  if (/^(human|manual|monitoring|human monitoring)( mode)?$/.test(one)) { hint.textContent = `Heard "${t}": human monitoring`; sendCommand('switch to human monitoring mode'); return; }
  if (/^(describe|look|explore)$/.test(one)) { hint.textContent = `Heard "${t}": ${one}`; sendCommand(one === 'explore' ? 'explore' : 'what do you see'); return; }
  if (!m && cmd.split(' ').length < 2) { hint.textContent = `Heard "${t}" (one word: ignored)`; return; }   // stray single words
  hint.textContent = `Heard "${t}": sending "${cmd}"`; sendCommand(cmd);
}
if ($('listenBtn')) {
  $('listenBtn').addEventListener('click', () => { if (LISTEN.starting) return; if (LISTEN.on) listenStop(); else listenStart(); });
  if ($('listenOffBtn')) $('listenOffBtn').addEventListener('click', () => { listenStop(); $('listenHint').textContent = 'Always-on listening is off.'; });
  if (localStorage.getItem('scoutOp.listen')) {      // browsers need one click on the page before the mic can start
    $('listenHint').textContent = 'Always-on listening was on: click anywhere on the page to start it again.';
    document.addEventListener('pointerdown', function once(e) {
      document.removeEventListener('pointerdown', once);
      if (e.target.closest && e.target.closest('#listenBtn')) return;   // the button's own click handles it
      listenStart();
    });
  }
}

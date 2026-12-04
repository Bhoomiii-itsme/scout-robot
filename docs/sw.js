/* Offline cache: after one visit with internet, the operator site (and the 41 MB offline voice model)
   loads without any network. Bump VERSION when files change. */
const VERSION = 'scout-op-v15';
const FILES = ['./', 'index.html', 'operator.js', 'wifiview.js', 'stt.js', 'style.css', 'manifest.webmanifest', 'icon.svg',
  'vosk/vosk.js', 'vosk/model.tar.gz'];
self.addEventListener('install', (e) => {
  e.waitUntil(caches.open(VERSION).then((c) => c.addAll(FILES)).then(() => self.skipWaiting()));
});
self.addEventListener('activate', (e) => {
  e.waitUntil(caches.keys().then((ks) => Promise.all(ks.filter((k) => k !== VERSION).map((k) => caches.delete(k))))
    .then(() => self.clients.claim()));
});
self.addEventListener('fetch', (e) => {
  const url = new URL(e.request.url);
  if (url.origin !== location.origin || e.request.method !== 'GET') return;
  // network first for the app code (so updates arrive), cache first for the big model
  const big = url.pathname.includes('/vosk/');
  e.respondWith(big
    ? caches.match(e.request, { ignoreSearch: true }).then((r) => r || fetch(e.request))
    : fetch(e.request).then((r) => { const copy = r.clone(); caches.open(VERSION).then((c) => c.put(e.request, copy)); return r; })
      .catch(() => caches.match(e.request, { ignoreSearch: true })));
});

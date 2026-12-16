/* WebNG.drive service worker.
   1. Offline play: the game, libraries, model, soundtrack and UI images are cached.
   2. Images (and the other big assets) are served from the cache instantly and refreshed in the background with a cheap
      conditional request, so they no longer reload on every visit and new versions show up on the next launch.
   3. It also adds the COOP/COEP headers (this file replaces coi-serviceworker.js), so SharedArrayBuffer stays available on GitHub Pages.
   4. v3: the physics worker, the JBeam solver, the vehicle layer and the .jbeam file are fetched network-first, so a new build never runs against stale code.
   5. v4: the solver extension and physics.wasm are network-first too (and precached for offline play).
   Bump VER whenever you want every player to drop the old cache. */
const VER = 'v4';
const CACHE = 'webng-' + VER;
const PRECACHE = [
  './', 'index.html', 'assets/engine-worklet.js',
  'assets/physics-worker.js', 'assets/jbeam.js', 'assets/jbeam-ext.js', 'assets/physics.wasm', 'assets/vehicle.js', 'assets/jbeam/b150.jbeam',
  'assets/webng_truck.glb', 'assets/webngdrive-soundtrack.mp3',
  'assets/vendor/babylon.js',
  'assets/vendor/twgsl.js', 'assets/vendor/twgsl.wasm',
  ...['menu-background', 'loading-bg', 'level-westcoast', 'dust-particle', 'smoke-particle',
    'tile-freeroam', 'tile-quickstart', 'tile-splitscreen', 'tile-career', 'tile-gameplay', 'tile-rally', 'tile-more',
    'vehicle-b150', 'vehicle-dseries', 'vehicle-civico',
    'config-stock', 'config-crawler', 'config-drift', 'config-derby', 'config-mz_stock', 'config-mz_sport'].map(n => 'assets/images/' + n + '.png')
];

self.addEventListener('install', e => {
  self.skipWaiting();
  e.waitUntil(caches.open(CACHE).then(c => Promise.allSettled(PRECACHE.map(u => c.add(new Request(u, { cache: 'reload' }))))));
});
self.addEventListener('activate', e => {
  e.waitUntil((async () => {
    for (const k of await caches.keys()) if (k.startsWith('webng-') && k !== CACHE) await caches.delete(k);
    await self.clients.claim();
  })());
});
self.addEventListener('message', e => {
  if (e.data && e.data.type === 'WNG_CLEAR_CACHE') e.waitUntil(caches.keys().then(ks => Promise.all(ks.map(k => caches.delete(k)))));
});

/* cross-origin isolation headers (what coi-serviceworker.js did) */
function coi(res) {
  if (!res || res.status === 0 || res.type === 'opaque' || res.type === 'opaqueredirect') return res;
  const h = new Headers(res.headers);
  h.set('Cross-Origin-Embedder-Policy', 'credentialless');
  h.set('Cross-Origin-Opener-Policy', 'same-origin');
  return new Response(res.body, { status: res.status, statusText: res.statusText, headers: h });
}

/* the audio element asks for byte ranges: answer them from the cached whole file */
async function ranged(req, res) {
  const m = /bytes=(\d*)-(\d*)/.exec(req.headers.get('range') || '');
  if (!m || res.status !== 200) return coi(res);
  const buf = await res.arrayBuffer(), len = buf.byteLength;
  let s = m[1] === '' ? Math.max(0, len - +m[2]) : +m[1], en = m[1] === '' || m[2] === '' ? len - 1 : Math.min(len - 1, +m[2]);
  if (s > en || s >= len) return new Response(null, { status: 416, headers: { 'Content-Range': 'bytes */' + len } });
  const h = new Headers(res.headers);
  h.set('Content-Range', `bytes ${s}-${en}/${len}`); h.set('Content-Length', String(en - s + 1));
  return coi(new Response(buf.slice(s, en + 1), { status: 206, statusText: 'Partial Content', headers: h }));
}

/* pages, scripts and the soft-body definition: network first (so updates arrive at once), cache when offline */
async function networkFirst(req) {
  const cache = await caches.open(CACHE);
  const net = fetch(req).then(r => { if (r && r.ok) cache.put(req, r.clone()); return r; });
  net.catch(() => {});
  try { return coi(await Promise.race([net, new Promise((_, no) => setTimeout(no, 4000))])); }
  catch (err) {
    const hit = (await cache.match(req, { ignoreSearch: true })) || (req.mode === 'navigate' && ((await cache.match('index.html')) || (await cache.match('./'))));
    if (hit) return coi(hit);
    return coi(await net);
  }
}

/* images, model, soundtrack, libraries: cache first, refreshed in the background */
async function staleWhileRevalidate(e) {
  const req = e.request, cache = await caches.open(CACHE), hit = await cache.match(req, { ignoreVary: true });
  const ranged_ = req.headers.has('range');
  const net = ranged_ ? Promise.resolve(null) : fetch(req, { cache: 'no-cache' }).then(r => { if (r && r.status === 200) cache.put(req, r.clone()); return r; }).catch(() => null);
  if (hit) { e.waitUntil(net); return ranged_ ? ranged(req, hit) : coi(hit); }
  if (ranged_) { try { return coi(await fetch(req)); } catch (err) { return Response.error(); } }
  const r = await net;
  return r ? coi(r) : Response.error();
}

/* fonts and the fallback CDNs: cache first */
async function crossOrigin(req) {
  const cache = await caches.open(CACHE), hit = await cache.match(req);
  if (hit) return hit;
  try { const r = await fetch(req); if (r && (r.ok || r.type === 'opaque')) cache.put(req, r.clone()); return r; }
  catch (err) { return Response.error(); }
}

/* HEAD probes (the game checks for twgsl.js that way) must also work offline */
async function head(req) {
  const hit = await caches.match(new Request(req.url));
  if (hit) return coi(new Response(null, { status: 200, headers: hit.headers }));
  try { return coi(await fetch(req)); } catch (err) { return new Response(null, { status: 504 }); }
}

const LIVE = /(\/|^)(index\.html|engine-worklet\.js|physics-worker\.js|jbeam\.js|jbeam-ext\.js|physics\.wasm|vehicle\.js|[^/]+\.jbeam)$/;
self.addEventListener('fetch', e => {
  const r = e.request;
  if (r.cache === 'only-if-cached' && r.mode !== 'same-origin') return;
  const u = new URL(r.url), same = u.origin === location.origin;
  if (r.method === 'HEAD' && same) { e.respondWith(head(r)); return; }
  if (r.method !== 'GET') return;
  if (!same) { e.respondWith(crossOrigin(r)); return; }
  const p = u.pathname;
  if (r.mode === 'navigate' || p.endsWith('/') || LIVE.test(p)) e.respondWith(networkFirst(r));
  else e.respondWith(staleWhileRevalidate(e));
});

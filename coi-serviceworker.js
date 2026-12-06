/*! Compact coi-serviceworker: adds COOP/COEP headers on static hosts (GitHub Pages) so SharedArrayBuffer works.
   Uses COEP "credentialless" so the Babylon/Jolt scripts and Google Fonts keep loading from other origins. */
if (typeof window === 'undefined') {
  self.addEventListener('install', () => self.skipWaiting());
  self.addEventListener('activate', e => e.waitUntil(self.clients.claim()));
  self.addEventListener('fetch', e => {
    const r = e.request;
    if (r.cache === 'only-if-cached' && r.mode !== 'same-origin') return;
    e.respondWith(fetch(r).then(res => {
      if (res.status === 0) return res; // opaque no-cors response: pass through untouched
      const h = new Headers(res.headers);
      h.set('Cross-Origin-Embedder-Policy', 'credentialless');
      h.set('Cross-Origin-Opener-Policy', 'same-origin');
      return new Response(res.body, { status: res.status, statusText: res.statusText, headers: h });
    }).catch(err => { console.error(err); return Response.error(); }));
  });
} else {
  (async () => {
    if (window.crossOriginIsolated || !window.isSecureContext || !navigator.serviceWorker) return;
    const src = document.currentScript.src;
    const reg = await navigator.serviceWorker.register(src);
    reg.addEventListener('updatefound', () => location.reload());
    if (reg.active && !navigator.serviceWorker.controller) location.reload(); // first visit: reload once so headers apply
  })().catch(e => console.warn('coi-serviceworker failed, running without SharedArrayBuffer', e));
}

// Serves the app from a cache, offline too. A new build is cached in the
// background once this file changes, and used from the next load.
self.importScripts('./service-worker-assets.js');

const CACHE_PREFIX = 'zimo-';
const { assets, version } = self.assetsManifest;
const cacheName = CACHE_PREFIX + version;
const { scope } = self.registration;
const indexUrl = new URL('index.html', scope).href;
const urls = new Set(assets.map(asset => new URL(asset.url, scope).href));

self.addEventListener('install', event => {
    // Takes over at once, as open pages loaded all their files at start.
    self.skipWaiting();
    event.waitUntil(caches.open(cacheName).then(cache => cache.addAll(
        assets.map(({ url, hash }) => new Request(url, {
            integrity: hash,
            // Revalidated, but for fingerprinted framework files.
            cache: url.startsWith('_framework/') ? 'default' : 'no-cache'
        })))));
});

self.addEventListener('activate', event => {
    event.waitUntil(caches.keys().then(keys => Promise.all(keys
        .filter(key => key.startsWith(CACHE_PREFIX) && key !== cacheName)
        .map(key => caches.delete(key)))));
});

self.addEventListener('fetch', event => {
    const { request } = event;
    // Every page address serves index.html.
    const url = request.mode === 'navigate' && !urls.has(request.url)
        ? indexUrl
        : request.url;
    if (request.method !== 'GET' || !urls.has(url))
        return;

    event.respondWith(caches.match(url, { cacheName }).then(response =>
        // Copied, as a redirect (index.html to /, say) can't answer a page.
        response?.redirected
            ? new Response(response.body, response)
            : response ?? fetch(request)));
});
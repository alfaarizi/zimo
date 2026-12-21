// In development, caches nothing, and clears what a published build cached.
self.addEventListener('install', () => self.skipWaiting());
self.addEventListener('activate', event => event.waitUntil(caches.keys()
    .then(keys => Promise.all(keys.map(key => caches.delete(key))))));
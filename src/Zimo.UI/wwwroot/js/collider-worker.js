// Builds colliders in a second .NET runtime, off the UI thread. Started with
// the app's own dotnet.js, without Blazor. Based on the .NET Web Workers guide.
// Fluent UI's library initializer fails to import here, without a document,
// and the runtime warns once and goes on.
// The app assembly's exports, as a promise, from the first job on.
let appExports = null;

self.addEventListener('message', async (
    { data: { id, dotnetUrl, positions, indices } }) => {
    function startRuntime() {
        appExports ??= (async () => {
            const { dotnet } = await import(dotnetUrl);
            const { getAssemblyExports, getConfig } = await dotnet.create();
            return getAssemblyExports(getConfig().mainAssemblyName);
        })();
        return appExports;
    }

    try {
        const { ColliderWorker } = (await startRuntime()).Zimo.UI.Collisions;
        const landingGear = ColliderWorker.DetectLandingGear(positions);
        const prisms = ColliderWorker.DecomposeMesh(positions, indices);
        self.postMessage(
            { id, prisms, landingGear },
            [prisms.buffer, landingGear.buffer]);
    } catch (error) {
        self.postMessage({ id, error: String(error) });
    }
});
/**
 * Calls method on dotNetHelper, at once, whenever the page is hidden, as it
 * is before it unloads, the last moment sure to come.
 */
export function onHidden(dotNetHelper, method) {
    const abortController = new AbortController();
    document.addEventListener('visibilitychange', () => {
        if (document.hidden)
            dotNetHelper.invokeMethod(method);
    }, { signal: abortController.signal });
    return { dispose: () => abortController.abort() };
}
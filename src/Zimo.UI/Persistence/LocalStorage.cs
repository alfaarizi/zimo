using System.Text.Json;
using Microsoft.JSInterop;

namespace Zimo.UI.Persistence;

/// <summary>
/// Values kept as JSON in the browser's local storage, which outlives the
/// page. One stored unreadable, or not as its type says, reads as none, as
/// every one does while storage is off.
/// </summary>
public sealed class LocalStorage(IJSRuntime js, ILogger<LocalStorage> logger)
{
    private static readonly JsonSerializerOptions Options
        = new(JsonSerializerOptions.Web)
        {
            RespectNullableAnnotations = true,
            RespectRequiredConstructorParameters = true
        };

    private readonly IJSInProcessRuntime _js = (IJSInProcessRuntime)js;

    public T? Get<T>(string key)
    {
        try
        {
            var json = _js.Invoke<string?>("localStorage.getItem", key);
            return json is null
                ? default
                : JsonSerializer.Deserialize<T>(json, Options);
        }
        catch (Exception exception)
            when (exception is JSException or JsonException or ArgumentException)
        {
            logger.LogWarning(exception, "Failed to read {Key}.", key);
            return default;
        }
    }

    // Unsaved when storage is full or off, as the page works on without it.
    public void Set<T>(string key, T value)
    {
        try
        {
            _js.InvokeVoid(
                "localStorage.setItem",
                key,
                JsonSerializer.Serialize(value, Options));
        }
        catch (JSException exception)
        {
            logger.LogWarning(exception, "Failed to save {Key}.", key);
        }
    }
}
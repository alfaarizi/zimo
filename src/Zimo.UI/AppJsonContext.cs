using System.Text.Json;
using System.Text.Json.Serialization;
using Zimo.UI.Collisions;
using Zimo.UI.Persistence;
using Zimo.UI.Towing;
using Zimo.Visualization.Primitives;

namespace Zimo.UI;

/// <summary>
/// The JSON the app stores and sends to JavaScript, generated at build time,
/// as reflection is slow in the browser.
/// </summary>
[JsonSourceGenerationOptions(
    JsonSerializerDefaults.Web,
    RespectNullableAnnotations = true,
    RespectRequiredConstructorParameters = true)]
[JsonSerializable(typeof(IReadOnlyList<BoxPrimitive>))]
[JsonSerializable(typeof(IReadOnlyDictionary<string, int[]>))]
[JsonSerializable(typeof(ColliderShapes))]
[JsonSerializable(typeof(string[]))]
[JsonSerializable(typeof(WorkspaceState))]
[JsonSerializable(typeof(DriveHandle))]
internal sealed partial class AppJsonContext : JsonSerializerContext;
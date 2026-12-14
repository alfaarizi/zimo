using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Serialization;
using Zimo.Assets;
using Zimo.UI.Persistence;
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
[JsonSerializable(typeof(Dictionary<string, int[]>))]
[JsonSerializable(typeof(ImmutableArray<PrismCollider>))]
[JsonSerializable(typeof(string[]))]
[JsonSerializable(typeof(WorkspaceState))]
internal sealed partial class AppJsonContext : JsonSerializerContext;
using System.Text.Json;
using System.Text.Json.Serialization;
using Zimo.UI.Collisions;
using Zimo.UI.Persistence;
using Zimo.UI.Towing;
using Zimo.Visualization.Primitives;

namespace Zimo.UI;

/// <summary>
/// The JSON the app stores, sends to JavaScript and reads from its vehicle
/// library, generated at build time, as reflection is slow in the browser.
/// </summary>
[JsonSourceGenerationOptions(
    JsonSerializerDefaults.Web,
    ReadCommentHandling = JsonCommentHandling.Skip,
    RespectNullableAnnotations = true,
    RespectRequiredConstructorParameters = true)]
[JsonSerializable(typeof(IReadOnlyList<BoxPrimitive>))]
[JsonSerializable(typeof(Dictionary<string, int[]>))]
[JsonSerializable(typeof(ColliderShapes))]
[JsonSerializable(typeof(string[]))]
[JsonSerializable(typeof(WorkspaceState))]
[JsonSerializable(typeof(VehicleLibrary.KinematicsPlayground))]
[JsonSerializable(typeof(IReadOnlyDictionary<string, VehicleLibrary.TugModel>))]
[JsonSerializable(typeof(Dictionary<string, TowingShapes>))]
[JsonSerializable(typeof(DriveHandle))]
internal sealed partial class AppJsonContext : JsonSerializerContext;
using System.Text.Json;
using System.Text.Json.Serialization.Metadata;
using Zimo.Planning.Vehicles;

namespace Zimo.UI.Towing;

/// <summary>
/// The tugs that a landing gear part can couple: the kinematics playground's
/// articulated vehicles, each its tug, its towbar, if any, and its tug's model.
/// </summary>
/// <remarks>
/// A preset couples the aircraft of the scene, so the playground's aircraft go
/// unused. Based on the vehicle libraries of swept path tools.
/// </remarks>
internal static class VehicleLibrary
{
    /// <summary>Gets the presets by id, in the playground's order.</summary>
    public static IReadOnlyDictionary<string, TugPreset> Presets { get; } = Load();

    private static Dictionary<string, TugPreset> Load()
    {
        var (tugs, articulatedVehicles) = Read(
            "kinematics-playground.json",
            AppJsonContext.Default.KinematicsPlayground);
        var models = Read(
            "tug-models.json",
            AppJsonContext.Default.IReadOnlyDictionaryStringTugModel);
        return articulatedVehicles.ToDictionary(
            entry => entry.Key,
            entry => new TugPreset(
                tugs[entry.Value.Tug],
                entry.Value.TowbarLength,
                models[entry.Value.Tug]));

        static T Read<T>(string name, JsonTypeInfo<T> typeInfo)
        {
            using var stream = typeof(VehicleLibrary).Assembly
                .GetManifestResourceStream(name)!;
            return JsonSerializer.Deserialize(stream, typeInfo)!;
        }
    }

    internal sealed record KinematicsPlayground(
        IReadOnlyDictionary<string, TugInfo> Tugs,
        IReadOnlyDictionary<string, ArticulatedVehicleEntry> ArticulatedVehicles);

    internal sealed record ArticulatedVehicleEntry(
        string Tug,
        double? TowbarLength = null);
}
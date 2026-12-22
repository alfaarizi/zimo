using System.Text.Json;
using System.Text.Json.Serialization.Metadata;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.UI.Towing;

/// <summary>
/// The tugs of the kinematics playground's articulated vehicles, each with its
/// towbar, if any, by the url of its model.
/// </summary>
/// <remarks>
/// An object drawing one of these models is that tug, as its url names the
/// model's content. A tug couples the aircraft of the scene, so the
/// playground's aircraft go unused. Based on the vehicle libraries of swept
/// path tools.
/// </remarks>
internal static class VehicleLibrary
{
    /// <summary>Gets the tugs by their models' urls.</summary>
    public static IReadOnlyDictionary<string, Tug> Tugs { get; } = Load();

    private static Dictionary<string, Tug> Load()
    {
        var (tugs, articulatedVehicles) = Read(
            "kinematics-playground.json",
            AppJsonContext.Default.KinematicsPlayground);
        var models = Read(
            "tug-models.json",
            AppJsonContext.Default.IReadOnlyDictionaryStringTugModel);
        return articulatedVehicles.Values.ToDictionary(
            vehicle => models[vehicle.Tug].Url.OriginalString,
            vehicle => new Tug(
                tugs[vehicle.Tug],
                vehicle.TowbarLength,
                models[vehicle.Tug].Center));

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

    internal sealed record TugModel(Uri Url, Point2d Center);
}
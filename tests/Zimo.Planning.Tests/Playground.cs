using System.Text.Json;
using System.Text.Json.Serialization;
using Zimo.Assets;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests;

/// <summary>
/// Represents the reference tugs, aircraft and articulated vehicles of
/// kinematics-playground.json.
/// </summary>
internal sealed record Playground(
    IReadOnlyDictionary<string, TugInfo> Tugs,
    IReadOnlyDictionary<string, Playground.AircraftEntry> Aircraft,
    IReadOnlyDictionary<string, Playground.ArticulatedVehicleEntry>
        ArticulatedVehicles)
{
    // Reads as the app does, plus comments for provenance, and fails on a
    // misspelled field.
    private static readonly JsonSerializerOptions SerializerOptions
        = new(JsonSerializerDefaults.Web)
        {
            ReadCommentHandling = JsonCommentHandling.Skip,
            RespectNullableAnnotations = true,
            RespectRequiredConstructorParameters = true,
            UnmappedMemberHandling = JsonUnmappedMemberHandling.Disallow
        };

    public static Playground Load()
        => JsonSerializer.Deserialize<Playground>(
            File.ReadAllText(Path.Combine(
                AppContext.BaseDirectory, "kinematics-playground.json")),
            SerializerOptions)!;

    public ArticulatedVehicle CreateArticulatedVehicle(string id)
    {
        var (tugId, aircraftId, towbarLength) = ArticulatedVehicles[id];
        var (landingGear, maxTowingAngle) = Aircraft[aircraftId];
        return new(Tugs[tugId], landingGear, maxTowingAngle, towbarLength);
    }

    internal sealed record AircraftEntry(
        LandingGear LandingGear,
        double MaxTowingAngle);

    internal sealed record ArticulatedVehicleEntry(
        string Tug,
        string Aircraft,
        double? TowbarLength = null);
}
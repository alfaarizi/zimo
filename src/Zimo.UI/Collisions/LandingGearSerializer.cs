using Zimo.Assets;

namespace Zimo.UI.Collisions;

/// <summary>
/// Serializes landing gear into doubles, to pass between .NET runtimes through
/// JavaScript.
/// </summary>
/// <remarks>
/// Landing gear is its main gear center as x and y, its track, its towed gear
/// center as x and y, then its floor Z. No landing gear serializes as no
/// values.
/// </remarks>
public static class LandingGearSerializer
{
    public static double[] Serialize(LandingGear? landingGear)
        => landingGear is { } gear
            ?
            [
                gear.MainGearCenter.X,
                gear.MainGearCenter.Y,
                gear.Track,
                gear.TowedGearCenter.X,
                gear.TowedGearCenter.Y,
                gear.FloorZ
            ]
            : [];

    public static LandingGear? Deserialize(ReadOnlySpan<double> values)
        => values is [
            var mainGearX,
            var mainGearY,
            var track,
            var towedGearX,
            var towedGearY,
            var floorZ]
            ? new(
                new(mainGearX, mainGearY),
                track,
                new(towedGearX, towedGearY),
                floorZ)
            : null;
}
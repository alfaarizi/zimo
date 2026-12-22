using Zimo.Core.Geometry;

namespace Zimo.Visualization.Primitives;

public readonly record struct BoxPrimitive(
    string Id,
    Obb2d Box,
    VisualStyle Style,
    double? MaxTowingAngle = null)
{
    /// <summary>
    /// Gets how far a tug may turn the towed gear of a landing gear part either
    /// side of its centerline, in degrees up to 180, or null while unknown.
    /// </summary>
    /// <remarks>In degrees, as the AMM gives its towing angle.</remarks>
    public double? MaxTowingAngle
    {
        get;
        init => field = ValidateMaxTowingAngle(value);
    } = ValidateMaxTowingAngle(MaxTowingAngle);

    // On init too, as JSON and with expressions set it there.
    private static double? ValidateMaxTowingAngle(double? maxTowingAngle)
        => maxTowingAngle is null or (> 0 and <= 180)
            ? maxTowingAngle
            : throw new ArgumentOutOfRangeException(nameof(MaxTowingAngle));
}
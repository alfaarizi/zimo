using Zimo.Core.Geometry;

namespace Zimo.Visualization.Primitives;

public readonly record struct BoxPrimitive(
    string Id,
    Obb2d Box,
    VisualStyle Style,
    double? MaxSteerAngle = null)
{
    /// <summary>
    /// Gets how far a tug may turn the towed gear of a landing gear part either
    /// side of its centerline, in degrees up to 180, or null while unknown.
    /// </summary>
    /// <remarks>In degrees, as aircraft data and Unreal's wheels give it.</remarks>
    public double? MaxSteerAngle
    {
        get;
        init => field = ValidateMaxSteerAngle(value);
    } = ValidateMaxSteerAngle(MaxSteerAngle);

    // On init too, as JSON and with expressions set it there.
    private static double? ValidateMaxSteerAngle(double? maxSteerAngle)
        => maxSteerAngle is null or (> 0 and <= 180)
            ? maxSteerAngle
            : throw new ArgumentOutOfRangeException(nameof(MaxSteerAngle));
}
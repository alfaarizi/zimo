using Zimo.Core.Geometry;

namespace Zimo.Visualization.Primitives;

public readonly record struct BoxPrimitive(
    string Id,
    Obb2d Box,
    VisualStyle Style,
    double? MaxTowingAngle = null,
    string? Tug = null,
    double TowingAngle = 0,
    double TowbarAngle = 0)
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

    /// <summary>
    /// Gets the preset of the tug that this box is, coupled at its parent
    /// landing gear part's towed gear, or null for any other box.
    /// </summary>
    public string? Tug { get; init; } = Tug;

    /// <summary>
    /// Gets a tug's angle at the towed gear, from the aircraft to the tug or
    /// towbar leading it, in degrees from -180 to 180, positive
    /// counterclockwise.
    /// </summary>
    public double TowingAngle
    {
        get;
        init => field = ValidateHitchAngle(value, nameof(TowingAngle));
    } = ValidateHitchAngle(TowingAngle, nameof(TowingAngle));

    /// <summary>
    /// Gets a tug's angle at its hitch, from its towbar to the tug, in degrees
    /// from -180 to 180, positive counterclockwise. Ignored for towbarless
    /// towing.
    /// </summary>
    public double TowbarAngle
    {
        get;
        init => field = ValidateHitchAngle(value, nameof(TowbarAngle));
    } = ValidateHitchAngle(TowbarAngle, nameof(TowbarAngle));

    // On init too, as JSON and with expressions set it there.
    private static double? ValidateMaxTowingAngle(double? maxTowingAngle)
        => maxTowingAngle is null or (> 0 and <= 180)
            ? maxTowingAngle
            : throw new ArgumentOutOfRangeException(nameof(MaxTowingAngle));

    private static double ValidateHitchAngle(double angle, string name)
        => angle is >= -180 and <= 180
            ? angle
            : throw new ArgumentOutOfRangeException(name);
}
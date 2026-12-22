using Zimo.Assets;

namespace Zimo.Planning.Vehicles;

/// <summary>Represents a tug and aircraft coupled directly or by a towbar.</summary>
/// <remarks>
/// Follows the tractor-trailer representation used in swept-path tools and
/// n-trailer kinematics.
/// </remarks>
public sealed record ArticulatedVehicle
{
    /// <summary>Gets the tug geometry and kinematic limits.</summary>
    public TugInfo Tug { get; }

    /// <summary>
    /// Gets the aircraft's landing gear, defining its axle at the main gear
    /// center and its hitch at the towed gear.
    /// </summary>
    public LandingGear LandingGear { get; }

    /// <summary>
    /// Gets the maximum towed gear angle to either side of the aircraft's
    /// centerline, in degrees, as specified in the aircraft maintenance manual.
    /// </summary>
    public double MaxTowingAngle { get; }

    /// <summary>
    /// Gets the towbar length from the tug hitch to the towed gear axle, in
    /// meters, or <see langword="null"/> for towbarless towing.
    /// </summary>
    public double? TowbarLength { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="ArticulatedVehicle"/> record.
    /// </summary>
    /// <exception cref="ArgumentNullException">
    /// <paramref name="tug"/> is <see langword="null"/>.
    /// </exception>
    /// <exception cref="ArgumentException">
    /// <paramref name="landingGear"/> does not have a positive wheelbase, or
    /// <paramref name="towbarLength"/> does not match the tug's towing configuration.
    /// </exception>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="maxTowingAngle"/> is outside (0, 180], or a specified
    /// <paramref name="towbarLength"/> is not finite and positive.
    /// </exception>
    public ArticulatedVehicle(
        TugInfo tug,
        LandingGear landingGear,
        double maxTowingAngle,
        double? towbarLength = null)
    {
        ArgumentNullException.ThrowIfNull(tug);
        if (landingGear.Wheelbase is not > 0)
            throw new ArgumentException(
                "The landing gear has no wheelbase.", nameof(landingGear));
        if (maxTowingAngle is not (> 0 and <= 180))
            throw new ArgumentOutOfRangeException(nameof(maxTowingAngle));
        if (towbarLength is not (null or (> 0 and < double.PositiveInfinity)))
            throw new ArgumentOutOfRangeException(nameof(towbarLength));
        if ((towbarLength is null) != (tug.MaxTowbarAngle is null))
            throw new ArgumentException(
                "A towbar length is needed exactly when the tug takes a towbar.",
                nameof(towbarLength));
        Tug = tug;
        LandingGear = landingGear;
        MaxTowingAngle = maxTowingAngle;
        TowbarLength = towbarLength;
    }
}
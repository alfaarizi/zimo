using Zimo.Core.Numerics;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Represents an aircraft's wheelbase and towing angle limit.
/// </summary>
/// <remarks>
/// The base link is at the main gear center. Its positive X-axis points toward
/// the towed gear (nose gear or tailwheel).
/// </remarks>
public readonly record struct AircraftInfo
{
    /// <summary>
    /// Gets the distance from the main gear center to the towed gear, in meters.
    /// </summary>
    public double Wheelbase { get; }

    /// <summary>
    /// Gets the maximum towing angle on either side of the aircraft centerline,
    /// in radians, as specified in the aircraft maintenance manual.
    /// </summary>
    public double MaxTowingAngle { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="AircraftInfo"/> struct.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="wheelbase"/> is not finite and positive, or
    /// <paramref name="maxTowingAngle"/> is outside (0, pi].
    /// </exception>
    public AircraftInfo(double wheelbase, double maxTowingAngle)
    {
        if (wheelbase is not (> 0 and < double.PositiveInfinity))
            throw new ArgumentOutOfRangeException(nameof(wheelbase));
        if (maxTowingAngle is not (> 0 and <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(maxTowingAngle));
        Wheelbase = wheelbase;
        MaxTowingAngle = maxTowingAngle;
    }

    /// <summary>
    /// Tests whether the normalized towing angle lies within the aircraft's limit.
    /// </summary>
    /// <remarks>Angles are normalized to [-pi, pi] radians.</remarks>
    internal bool IsTowingAngleWithinLimits(double towingAngle)
        => Math.Abs(Pose2d.NormalizeAngle(towingAngle)) <= MaxTowingAngle;

    /// <summary>
    /// Returns the towed gear position for the specified aircraft pose.
    /// </summary>
    public Point2d GetCouplingPoint(Pose2d aircraftPose)
        => aircraftPose.TransformPoint(new(Wheelbase, 0));
}
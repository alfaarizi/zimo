namespace Zimo.Planning.Vehicles;

/// <summary>Represents a tug's towing geometry and kinematic limits.</summary>
/// <remarks>
/// The pose origin is the base link, modeled as the no-slip point: the rear
/// axle for front steering, the front axle for rear steering, the wheelbase
/// midpoint for coordinated all-wheel steering, or the drive axle midpoint
/// for differential drive. Based on Autoware's base link convention.
/// The positive X-axis points away from the aircraft, regardless of the tug's
/// facing direction. Lengths are in meters and angles in degrees.
/// </remarks>
public sealed record TugInfo
{
    /// <summary>Gets the tug's kinematic motion model.</summary>
    public MotionModel MotionModel { get; }

    /// <summary>
    /// Gets the longitudinal offset from the base link to the hitch pivot, in
    /// meters. Positive behind the base link and negative ahead of it.
    /// </summary>
    public double HitchOffset { get; }

    /// <summary>
    /// Gets the effective wheelbase of the Ackermann bicycle model, in meters.
    /// </summary>
    public double Wheelbase { get; }

    /// <summary>
    /// Gets the maximum steering angle of the Ackermann bicycle model,
    /// in degrees.
    /// </summary>
    public double MaxSteerAngle { get; }

    /// <summary>
    /// Gets the maximum angle between the tug and towbar, in degrees,
    /// or <see langword="null"/> for towbarless towing.
    /// </summary>
    public double? MaxTowbarAngle { get; }

    /// <summary>
    /// Gets the maximum curvature, in inverse meters, or positive infinity
    /// for differential drive, which supports rotation in place.
    /// </summary>
    /// <remarks>Based on the kinematic bicycle model.</remarks>
    public double MaxCurvature
        => MotionModel == MotionModel.Ackermann
            ? Math.Tan(double.DegreesToRadians(MaxSteerAngle)) / Wheelbase
            : double.PositiveInfinity;

    /// <summary>
    /// Initializes a new instance of the <see cref="TugInfo"/> record.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="motionModel"/> is undefined,
    /// <paramref name="hitchOffset"/> is not finite, or
    /// <paramref name="maxTowbarAngle"/> is specified and outside (0, 180].
    /// For Ackermann steering, <paramref name="wheelbase"/> must be finite and
    /// positive, and <paramref name="maxSteerAngle"/> must be in (0, 90).
    /// </exception>
    public TugInfo(
        MotionModel motionModel,
        double hitchOffset,
        double wheelbase = 0,
        double maxSteerAngle = 0,
        double? maxTowbarAngle = null)
    {
        if (!Enum.IsDefined(motionModel))
            throw new ArgumentOutOfRangeException(nameof(motionModel));
        if (!double.IsFinite(hitchOffset))
            throw new ArgumentOutOfRangeException(nameof(hitchOffset));
        if (motionModel == MotionModel.Ackermann)
        {
            if (!double.IsFinite(wheelbase) || wheelbase <= 0)
                throw new ArgumentOutOfRangeException(nameof(wheelbase));
            if (maxSteerAngle is not (> 0 and < 90))
                throw new ArgumentOutOfRangeException(nameof(maxSteerAngle));
        }
        if (maxTowbarAngle is not (null or (> 0 and <= 180)))
            throw new ArgumentOutOfRangeException(nameof(maxTowbarAngle));
        MotionModel = motionModel;
        HitchOffset = hitchOffset;
        Wheelbase = wheelbase;
        MaxSteerAngle = maxSteerAngle;
        MaxTowbarAngle = maxTowbarAngle;
    }
}
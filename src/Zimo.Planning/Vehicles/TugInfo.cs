using System.Runtime.CompilerServices;
using Zimo.Core.Numerics;

namespace Zimo.Planning.Vehicles;

/// <summary>Represents a tug's geometry and kinematic limits.</summary>
/// <remarks>
/// The base link is the no-slip point. It lies on the rear axle for front
/// steering, the front axle for rear steering, midway between axles for
/// coordinated all-wheel steering, or at the drive axle midpoint for
/// differential drive. The positive X-axis points away from the aircraft
/// regardless of which way the tug faces. Based on Autoware's base link
/// convention.
/// </remarks>
public readonly record struct TugInfo
{
    /// <summary>Gets the tug's kinematic motion model.</summary>
    public MotionModel MotionModel { get; }

    /// <summary>
    /// Gets the signed hitch offset from the base link, in meters. Positive
    /// offsets place the hitch behind the base link.
    /// </summary>
    public double HitchOffset { get; }

    /// <summary>
    /// Gets the effective wheelbase of the Ackermann bicycle model, in meters.
    /// </summary>
    public double Wheelbase { get; }

    /// <summary>
    /// Gets the maximum steering angle of the Ackermann bicycle model,
    /// in radians.
    /// </summary>
    public double MaxSteerAngle { get; }

    /// <summary>
    /// Gets the maximum angle between the tug and towbar, in radians,
    /// or <see langword="null"/> for towbarless towing.
    /// </summary>
    public double? MaxTowbarAngle { get; }

    /// <summary>
    /// Gets the towbar length from the tug hitch to the towed gear axle, in
    /// meters, or <see langword="null"/> for towbarless towing.
    /// </summary>
    public double? TowbarLength { get; }

    /// <summary>
    /// Gets the maximum curvature in inverse meters. Differential drive permits
    /// in-place rotation and returns positive infinity.
    /// </summary>
    public double MaxCurvature { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="TugInfo"/> struct.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="motionModel"/> is undefined,
    /// <paramref name="hitchOffset"/> is not finite,
    /// <paramref name="maxTowbarAngle"/> is specified and outside (0, pi], or
    /// <paramref name="towbarLength"/> is specified and not finite and positive.
    /// For Ackermann steering, <paramref name="wheelbase"/> must be finite and
    /// positive, and <paramref name="maxSteerAngle"/> must be in (0, pi / 2).
    /// </exception>
    /// <exception cref="ArgumentException">
    /// Only one of <paramref name="maxTowbarAngle"/> and
    /// <paramref name="towbarLength"/> is specified.
    /// </exception>
    public TugInfo(
        MotionModel motionModel,
        double hitchOffset,
        double wheelbase = 0,
        double maxSteerAngle = 0,
        double? maxTowbarAngle = null,
        double? towbarLength = null)
    {
        if (!Enum.IsDefined(motionModel))
            throw new ArgumentOutOfRangeException(nameof(motionModel));
        if (!double.IsFinite(hitchOffset))
            throw new ArgumentOutOfRangeException(nameof(hitchOffset));
        if (motionModel == MotionModel.Ackermann)
        {
            if (!double.IsFinite(wheelbase) || wheelbase <= 0)
                throw new ArgumentOutOfRangeException(nameof(wheelbase));
            if (maxSteerAngle is not (> 0 and < Math.PI / 2))
                throw new ArgumentOutOfRangeException(nameof(maxSteerAngle));
        }
        if (maxTowbarAngle is not (null or (> 0 and <= Math.PI)))
            throw new ArgumentOutOfRangeException(nameof(maxTowbarAngle));
        if (towbarLength is not (null or (> 0 and < double.PositiveInfinity)))
            throw new ArgumentOutOfRangeException(nameof(towbarLength));
        if ((towbarLength is null) != (maxTowbarAngle is null))
            throw new ArgumentException(
                "A towbar needs both a length and a max angle.",
                nameof(towbarLength));
        MotionModel = motionModel;
        HitchOffset = hitchOffset;
        Wheelbase = wheelbase;
        MaxSteerAngle = maxSteerAngle;
        MaxTowbarAngle = maxTowbarAngle;
        TowbarLength = towbarLength;
        MaxCurvature = motionModel == MotionModel.Ackermann
            ? ComputeCurvature(maxSteerAngle)
            : double.PositiveInfinity;
    }

    /// <summary>
    /// Computes the Ackermann path curvature in inverse meters.
    /// </summary>
    /// <param name="steerAngle">The steering angle, in radians.</param>
    /// <remarks>
    /// Uses the kinematic bicycle model. Named after Autoware's
    /// calcCurvatureFromSteerAngle.
    /// </remarks>
    public double ComputeCurvature(double steerAngle)
        => Math.Tan(steerAngle) / Wheelbase;

    /// <summary>
    /// Tests whether the normalized towbar angle is within the tug's limit.
    /// </summary>
    /// <remarks>
    /// Always returns <see langword="true"/> for towbarless towing. The
    /// normalized range is [-pi, pi] radians.
    /// </remarks>
    public bool IsTowbarAngleWithinLimits(double towbarAngle)
        => MaxTowbarAngle is not { } maxTowbarAngle
            || Math.Abs(Pose2d.NormalizeAngle(towbarAngle)) <= maxTowbarAngle;

    /// <summary>
    /// Returns the hitch position for the specified tug pose.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Point2d GetHitch(Pose2d tugPose)
        => tugPose.TransformPoint(new(-HitchOffset, 0));

    /// <summary>
    /// Returns the coupling point at the free end of the towbar or at the hitch
    /// for direct coupling.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Point2d GetCouplingPoint(Pose2d tugPose, double towbarAngle)
    {
        var hitch = GetHitch(tugPose);
        if (TowbarLength is not { } towbarLength)
            return hitch;

        var (sin, cos) = Math.SinCos(tugPose.Theta - towbarAngle);
        return hitch - towbarLength * new Point2d(cos, sin);
    }

    /// <summary>
    /// Returns the towbar midpoint pose, facing the tug hitch. Without a
    /// towbar, the midpoint coincides with the hitch.
    /// </summary>
    public Pose2d GetTowbarPose(Pose2d tugPose, double towbarAngle)
    {
        var (x, y) = GetHitch(tugPose);
        return new Pose2d(x, y, tugPose.Theta - towbarAngle)
            .TransformPose(new(-(TowbarLength ?? 0) / 2, 0, 0));
    }
}
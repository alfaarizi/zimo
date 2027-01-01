using System.Text.Json.Serialization;
using Zimo.Core.Numerics;

namespace Zimo.Visualization;

/// <summary>
/// Represents an oriented 2D box with length along its local X-axis
/// and width along its local Y-axis.
/// </summary>
public readonly record struct Obb2d
{
    public Pose2d Pose
    {
        get;
        init
        {
            if (!double.IsFinite(value.X)
                || !double.IsFinite(value.Y)
                || !double.IsFinite(value.Theta))
                throw new ArgumentException("Invalid pose.", nameof(value));
            field = value;
        }
    }

    public double HalfLength { get; }
    public double HalfWidth { get; }

    [JsonConstructor]
    public Obb2d(Pose2d pose, double halfLength, double halfWidth)
    {
        if (!double.IsFinite(halfLength) || halfLength < 0)
            throw new ArgumentOutOfRangeException(nameof(halfLength));
        if (!double.IsFinite(halfWidth) || halfWidth < 0)
            throw new ArgumentOutOfRangeException(nameof(halfWidth));
        Pose = pose;
        HalfLength = halfLength;
        HalfWidth = halfWidth;
    }

    /// <summary>
    /// Tests whether the box overlaps or touches <paramref name="other"/>.
    /// </summary>
    public bool Intersects(Obb2d other)
    {
        var relativePose = Pose.InverseTransformPose(other.Pose);
        var centerInOtherFrame
            = other.Pose.InverseTransformPoint(new(Pose.X, Pose.Y));
        var absCosDelta = Math.Abs(relativePose.CosTheta);
        var absSinDelta = Math.Abs(relativePose.SinTheta);
        return
            Math.Abs(relativePose.X)
                <= HalfLength
                    + other.HalfLength * absCosDelta
                    + other.HalfWidth * absSinDelta
            && Math.Abs(relativePose.Y)
                <= HalfWidth
                    + other.HalfLength * absSinDelta
                    + other.HalfWidth * absCosDelta
            && Math.Abs(centerInOtherFrame.X)
                <= other.HalfLength
                    + HalfLength * absCosDelta
                    + HalfWidth * absSinDelta
            && Math.Abs(centerInOtherFrame.Y)
                <= other.HalfWidth
                    + HalfLength * absSinDelta
                    + HalfWidth * absCosDelta;
    }

    /// <summary>Gets the smallest axis-aligned box that encloses the box.</summary>
    public Obb2d GetAabb()
    {
        var absSinTheta = Math.Abs(Pose.SinTheta);
        var absCosTheta = Math.Abs(Pose.CosTheta);
        return new(
            new(Pose.X, Pose.Y, 0),
            absCosTheta * HalfLength + absSinTheta * HalfWidth,
            absSinTheta * HalfLength + absCosTheta * HalfWidth);
    }
}
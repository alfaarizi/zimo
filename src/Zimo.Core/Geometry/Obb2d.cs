using System.Text.Json.Serialization;
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>
/// Represents an oriented 2D box with length along its local Y-axis 
/// and width along its local X-axis.
/// </summary>
public readonly record struct Obb2d
{
    public Pose2d Pose { get; }
    public double HalfLength { get; }
    public double HalfWidth { get; }

    [JsonConstructor]
    public Obb2d(Pose2d pose, double halfLength, double halfWidth)
    {
        if (!double.IsFinite(pose.X)
            || !double.IsFinite(pose.Y)
            || !double.IsFinite(pose.Theta))
            throw new ArgumentException("Invalid pose.", nameof(pose));
        if (!double.IsFinite(halfLength) || halfLength < 0)
            throw new ArgumentOutOfRangeException(nameof(halfLength));
        if (!double.IsFinite(halfWidth) || halfWidth < 0)
            throw new ArgumentOutOfRangeException(nameof(halfWidth));
        Pose = pose;
        HalfLength = halfLength;
        HalfWidth = halfWidth;
    }

    /// <summary>
    /// Tests whether a point lies inside or on the boundary of the box.
    /// </summary>
    public bool Contains(Point2d point)
    {
        var local = Pose.InverseTransformPoint(point);
        return Math.Abs(local.X) <= HalfWidth
                && Math.Abs(local.Y) <= HalfLength;
    }

    public Aabb2d GetAabb()
    {
        var absSinTheta = Math.Abs(Pose.SinTheta);
        var absCosTheta = Math.Abs(Pose.CosTheta);
        var halfExtentX = absSinTheta * HalfLength + absCosTheta * HalfWidth;
        var halfExtentY = absCosTheta * HalfLength + absSinTheta * HalfWidth;
        return new(
            new(Pose.X - halfExtentX, Pose.Y - halfExtentY),
            new(Pose.X + halfExtentX, Pose.Y + halfExtentY));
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
            Math.Abs(relativePose.Y)
                <= HalfLength
                    + other.HalfLength * absCosDelta
                    + other.HalfWidth * absSinDelta
            && Math.Abs(relativePose.X)
                <= HalfWidth
                    + other.HalfLength * absSinDelta
                    + other.HalfWidth * absCosDelta
            && Math.Abs(centerInOtherFrame.Y)
                <= other.HalfLength
                    + HalfLength * absCosDelta
                    + HalfWidth * absSinDelta
            && Math.Abs(centerInOtherFrame.X)
                <= other.HalfWidth
                    + HalfLength * absSinDelta
                    + HalfWidth * absCosDelta;
    }
}
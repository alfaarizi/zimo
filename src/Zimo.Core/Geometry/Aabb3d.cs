using System.Runtime.CompilerServices;
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents an axis-aligned bounding box in 3D space.</summary>
public readonly record struct Aabb3d(Point3d Min, Point3d Max)
{
    /// <summary>Computes the center of the box.</summary>
    public Point3d ComputeCenter()
        => 0.5 * (Min + Max);

    /// <summary>Computes the surface area of the box, in square meters.</summary>
    public double ComputeSurfaceArea()
    {
        var (length, width, height) = Max - Min;
        return 2 * (length * width + width * height + height * length);
    }

    /// <summary>Computes the smallest box that encloses both boxes.</summary>
    public Aabb3d Union(in Aabb3d other)
        => new(
            new(
                Math.Min(Min.X, other.Min.X),
                Math.Min(Min.Y, other.Min.Y),
                Math.Min(Min.Z, other.Min.Z)),
            new(
                Math.Max(Max.X, other.Max.X),
                Math.Max(Max.Y, other.Max.Y),
                Math.Max(Max.Z, other.Max.Z)));

    /// <summary>
    /// Tests whether the boxes overlap or touch, with <paramref name="otherPose"/>
    /// expressed in this box's frame.
    /// </summary>
    /// <remarks>
    /// Uses the separating axis theorem (SAT) with both boxes' axes. Based on FCL's
    /// obbDisjoint.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool Intersects(in Aabb3d other, in Pose2d otherPose)
    {
        if (Max.Z < other.Min.Z || other.Max.Z < Min.Z)
            return false;

        // Accounts for rounding, in meters.
        const double LinearSlop = 1e-9;
        var halfLength = (Max.X - Min.X) / 2 + LinearSlop;
        var halfWidth = (Max.Y - Min.Y) / 2 + LinearSlop;
        var otherHalfLength = (other.Max.X - other.Min.X) / 2;
        var otherHalfWidth = (other.Max.Y - other.Min.Y) / 2;
        var sin = otherPose.SinTheta;
        var cos = otherPose.CosTheta;
        var absSin = Math.Abs(sin);
        var absCos = Math.Abs(cos);
        var delta = otherPose.TransformPoint(other.ComputeCenter().ToPoint2d())
            - ComputeCenter().ToPoint2d();
        return Math.Abs(delta.X)
                <= halfLength + absCos * otherHalfLength + absSin * otherHalfWidth
            && Math.Abs(delta.Y)
                <= halfWidth + absSin * otherHalfLength + absCos * otherHalfWidth
            && Math.Abs(cos * delta.X + sin * delta.Y)
                <= otherHalfLength + absCos * halfLength + absSin * halfWidth
            && Math.Abs(cos * delta.Y - sin * delta.X)
                <= otherHalfWidth + absSin * halfLength + absCos * halfWidth;
    }
}
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents an axis-aligned bounding box in 2D space.</summary>
public readonly record struct Aabb2d
{
    public Point2d Min { get; }
    public Point2d Max { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="Aabb2d"/> struct.
    /// </summary>
    /// <exception cref="ArgumentException">
    /// A coordinate is not finite, or <paramref name="min"/> exceeds
    /// <paramref name="max"/>.
    /// </exception>
    public Aabb2d(Point2d min, Point2d max)
    {
        if (!double.IsFinite(min.X)
            || !double.IsFinite(min.Y)
            || !double.IsFinite(max.X)
            || !double.IsFinite(max.Y)
            || min.X > max.X
            || min.Y > max.Y)
            throw new ArgumentException("Invalid AABB bounds");
        Min = min;
        Max = max;
    }

    /// <summary>
    /// Tests whether a point lies inside or on the boundary of the box.
    /// </summary>
    public bool Contains(Point2d point)
        => point.X >= Min.X
            && point.X <= Max.X
            && point.Y >= Min.Y
            && point.Y <= Max.Y;

    /// <summary>
    /// Tests whether the box overlaps or touches <paramref name="other"/>.
    /// </summary>
    public bool Intersects(Aabb2d other)
        => Min.X <= other.Max.X
            && Max.X >= other.Min.X
            && Min.Y <= other.Max.Y
            && Max.Y >= other.Min.Y;
}
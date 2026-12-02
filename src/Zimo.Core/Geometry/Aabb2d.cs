using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>
/// Represents an axis-aligned bounding box in 2D space.
/// </summary>
public readonly record struct Aabb2d
{
    /// <summary>
    /// Gets the minimum corner of the bounding box (lower-left).
    /// </summary>
    public Point2d Min { get; }

    /// <summary>
    /// Gets the maximum corner of the bounding box (upper-right).
    /// </summary>
    public Point2d Max { get; }
    
    /// <summary>
    /// Initializes a new instance of the <see cref="Aabb2"/> struct with the specified minimum and maximum corners.
    /// </summary>
    /// <param name="min">The minimum corner of the bounding box.</param>
    /// <param name="max">The maximum corner of the bounding box.</param>
    /// <exception cref="ArgumentException"></exception>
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
    /// Determines whether this bounding box contains a point.
    /// </summary>
    /// <param name="point">The point to check.</param>
    /// <returns>true if the bounding box contains the point; otherwise, false.</returns>
    public bool Contains(Point2d point)
        => point.X >= Min.X
            && point.X <= Max.X
            && point.Y >= Min.Y
            && point.Y <= Max.Y;

    /// <summary>
    /// Determines whether this bounding box intersects with another bounding box.
    /// </summary>
    /// <param name="other">The other bounding box.</param>
    /// <returns>true if the bounding boxes intersect; otherwise, false.</returns>
    public bool Intersects(Aabb2d other)
        => Min.X <= other.Max.X
            && Max.X >= other.Min.X
            && Min.Y <= other.Max.Y
            && Max.Y >= other.Min.Y;
}
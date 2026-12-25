using Zimo.Core.Numerics;

namespace Zimo.Visualization;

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
}
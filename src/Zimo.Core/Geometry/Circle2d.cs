using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents a circle in 2D space.</summary>
public readonly record struct Circle2d(Point2d Center, double Radius)
{
    /// <summary>
    /// Tests whether a point lies inside or on the boundary of the circle.
    /// </summary>
    public bool Contains(Point2d point)
        => Point2d.Distance(Center, point) <= Radius;
}
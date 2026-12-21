using System.Runtime.CompilerServices;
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

    /// <summary>
    /// Tests whether the circle overlaps or touches <paramref name="other"/>.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool Intersects(Circle2d other)
    {
        var delta = other.Center - Center;
        var radiusSum = Radius + other.Radius;
        return Point2d.Dot(delta, delta) <= radiusSum * radiusSum;
    }

    /// <summary>Computes the minimum enclosing circle of a set of points.</summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="points"/> is empty.
    /// </exception>
    /// <remarks>
    /// Uses Welzl's iterative MiniDisc algorithm, with expected O(n) time for
    /// randomly ordered points. Recomputes the radius to account for rounding.
    /// </remarks>
    public static Circle2d CreateMinEnclosing(ReadOnlySpan<Point2d> points)
    {
        ArgumentOutOfRangeException.ThrowIfZero(points.Length, nameof(points));

        var circle = new Circle2d(points[0], 0);
        for (var firstIndex = 1; firstIndex < points.Length; firstIndex++)
        {
            if (circle.Contains(points[firstIndex]))
                continue;

            // points[firstIndex] lies on the boundary.
            circle = new(points[firstIndex], 0);
            for (var secondIndex = 0; secondIndex < firstIndex; secondIndex++)
            {
                if (circle.Contains(points[secondIndex]))
                    continue;

                // points[firstIndex] and points[secondIndex] lie on the boundary.
                circle = CreateFromDiameter(points[firstIndex], points[secondIndex]);
                for (var thirdIndex = 0; thirdIndex < secondIndex; thirdIndex++)
                    if (!circle.Contains(points[thirdIndex]))
                        circle = CreateCircumcircle(
                            points[firstIndex],
                            points[secondIndex],
                            points[thirdIndex]);
            }
        }

        // Recomputes the radius from the farthest point to account for rounding.
        var radius = 0d;
        foreach (var point in points)
            radius = Math.Max(radius, Point2d.Distance(circle.Center, point));
        return circle with { Radius = radius };

        static Circle2d CreateFromDiameter(Point2d a, Point2d b)
        {
            var center = (a + b) / 2;
            return new(center, Point2d.Distance(center, a));
        }

        // Uses the farthest pair as the diameter when the three points are collinear.
        static Circle2d CreateCircumcircle(Point2d a, Point2d b, Point2d c)
        {
            var ab = b - a;
            var ac = c - a;
            var denominator = 2 * Point2d.Cross(ab, ac);
            if (denominator == 0)
            {
                var abCircle = CreateFromDiameter(a, b);
                var acCircle = CreateFromDiameter(a, c);
                var bcCircle = CreateFromDiameter(b, c);
                return abCircle.Radius >= Math.Max(acCircle.Radius, bcCircle.Radius)
                    ? abCircle
                    : acCircle.Radius >= bcCircle.Radius ? acCircle : bcCircle;
            }

            var abSquared = Point2d.Dot(ab, ab);
            var acSquared = Point2d.Dot(ac, ac);
            var center = a + new Point2d(
                ac.Y * abSquared - ab.Y * acSquared,
                ab.X * acSquared - ac.X * abSquared) / denominator;
            return new(center, Point2d.Distance(center, a));
        }
    }
}
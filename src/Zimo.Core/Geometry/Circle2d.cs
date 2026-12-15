using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents a circle in 2D space.</summary>
public readonly record struct Circle2d(Point2d Center, double Radius)
{
    /// <summary>
    /// Determines whether a point lies inside the circle or on its boundary.
    /// </summary>
    public bool Contains(Point2d point)
        => Distance(Center, point) <= Radius;

    /// <summary>
    /// Determines whether the circle and <paramref name="other"/> overlap.
    /// </summary>
    public bool Intersects(Circle2d other)
    {
        var deltaX = other.Center.X - Center.X;
        var deltaY = other.Center.Y - Center.Y;
        var radiusSum = Radius + other.Radius;
        return deltaX * deltaX + deltaY * deltaY <= radiusSum * radiusSum;
    }

    /// <summary>Computes the minimum enclosing circle of a set of points.</summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="points"/> is empty.
    /// </exception>
    /// <remarks>
    /// Uses Welzl's algorithm in its iterative MiniDisc form. The result is exact
    /// and takes O(n) expected time for points in random order.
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

        // Radius from the farthest point, so rounding never leaves a point outside.
        var radius = 0d;
        foreach (var point in points)
            radius = Math.Max(radius, Distance(circle.Center, point));
        return circle with { Radius = radius };
    }

    private static Circle2d CreateFromDiameter(Point2d a, Point2d b)
    {
        var center = new Point2d((a.X + b.X) / 2, (a.Y + b.Y) / 2);
        return new(center, Distance(center, a));
    }

    // The circumcircle of a, b and c,
    // or the circle on the farthest pair when they are collinear.
    private static Circle2d CreateCircumcircle(Point2d a, Point2d b, Point2d c)
    {
        var abX = b.X - a.X;
        var abY = b.Y - a.Y;
        var acX = c.X - a.X;
        var acY = c.Y - a.Y;
        var denominator = 2 * (abX * acY - abY * acX);
        if (denominator == 0)
        {
            var abCircle = CreateFromDiameter(a, b);
            var acCircle = CreateFromDiameter(a, c);
            var bcCircle = CreateFromDiameter(b, c);
            return abCircle.Radius >= Math.Max(acCircle.Radius, bcCircle.Radius)
                ? abCircle
                : acCircle.Radius >= bcCircle.Radius ? acCircle : bcCircle;
        }

        var abSquared = abX * abX + abY * abY;
        var acSquared = acX * acX + acY * acY;
        var center = new Point2d(
            a.X + (acY * abSquared - abY * acSquared) / denominator,
            a.Y + (abX * acSquared - acX * abSquared) / denominator);
        return new(center, Distance(center, a));
    }

    private static double Distance(Point2d a, Point2d b)
    {
        var deltaX = b.X - a.X;
        var deltaY = b.Y - a.Y;
        return Math.Sqrt(deltaX * deltaX + deltaY * deltaY);
    }
}
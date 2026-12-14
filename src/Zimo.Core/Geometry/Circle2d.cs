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

    /// <summary>
    /// Computes the maximum inscribed circle of a convex polygon, centered at its
    /// Chebyshev center.
    /// </summary>
    /// <remarks>
    /// Tests the point equidistant from every triple of edges in O(n^4) time.
    /// </remarks>
    public static Circle2d CreateMaxInscribed(ConvexPolygon2d polygon)
    {
        var edgeCount = polygon.Normals.Length;
        var bestCircle = new Circle2d(polygon.Vertices[0], 0);

        for (var edgeA = 0; edgeA < edgeCount; edgeA++)
            for (var edgeB = edgeA + 1; edgeB < edgeCount; edgeB++)
                for (var edgeC = edgeB + 1; edgeC < edgeCount; edgeC++)
                {
                    // Parallel edges yield NaN, which never compares greater.
                    var center = ComputeEquidistantPoint(
                        polygon,
                        edgeA,
                        edgeB,
                        edgeC);
                    var radius = ComputeSignedDistanceToBoundary(polygon, center);
                    if (radius > bestCircle.Radius)
                        bestCircle = new(center, radius);
                }

        return bestCircle;
    }

    // The point equidistant from the lines of edges A, B and C. Each line is
    // dot(normal, p) = dot(normal, vertex). Subtracting the line of C from those
    // of A and B gives the 2x2 system a p = b, solved by Cramer's rule.
    private static Point2d ComputeEquidistantPoint(
        ConvexPolygon2d polygon,
        int edgeA,
        int edgeB,
        int edgeC)
    {
        var vertices = polygon.Vertices;
        var normals = polygon.Normals;
        var offsetC = Dot(normals[edgeC], vertices[edgeC]);

        var a11 = normals[edgeA].X - normals[edgeC].X;
        var a12 = normals[edgeA].Y - normals[edgeC].Y;
        var b1 = Dot(normals[edgeA], vertices[edgeA]) - offsetC;

        var a21 = normals[edgeB].X - normals[edgeC].X;
        var a22 = normals[edgeB].Y - normals[edgeC].Y;
        var b2 = Dot(normals[edgeB], vertices[edgeB]) - offsetC;

        var determinant = a11 * a22 - a12 * a21;
        return new(
            (b1 * a22 - a12 * b2) / determinant,
            (a11 * b2 - b1 * a21) / determinant);
    }

    // Signed distance from point to the nearest edge line (negative if outside).
    private static double ComputeSignedDistanceToBoundary(
        ConvexPolygon2d polygon,
        Point2d point)
    {
        var distance = double.MaxValue;
        for (var edgeIndex = 0; edgeIndex < polygon.Normals.Length; edgeIndex++)
        {
            var normal = polygon.Normals[edgeIndex];
            distance = Math.Min(
                distance,
                Dot(normal, polygon.Vertices[edgeIndex]) - Dot(normal, point));
        }
        return distance;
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

    private static double Dot(Point2d a, Point2d b)
        => a.X * b.X + a.Y * b.Y;

    private static double Distance(Point2d a, Point2d b)
    {
        var deltaX = b.X - a.X;
        var deltaY = b.Y - a.Y;
        return Math.Sqrt(deltaX * deltaX + deltaY * deltaY);
    }
}
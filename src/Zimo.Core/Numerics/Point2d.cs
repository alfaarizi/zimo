namespace Zimo.Core.Numerics;

/// <summary>Represents a point in 2D space.</summary>
/// <remarks>
/// Points are ordered lexicographically by X, then Y, for monotone chain hull
/// construction. Based on CGAL's Point_2.
/// </remarks>
public readonly record struct Point2d(double X, double Y) : IComparable<Point2d>
{
    public static double Distance(Point2d a, Point2d b)
    {
        var deltaX = b.X - a.X;
        var deltaY = b.Y - a.Y;
        return Math.Sqrt(deltaX * deltaX + deltaY * deltaY);
    }

    /// <summary>
    /// Computes the signed 2D cross product of the vectors from
    /// <paramref name="origin"/> to <paramref name="a"/> and
    /// <paramref name="b"/>. Positive when <paramref name="b"/> lies to the
    /// left of the line from <paramref name="origin"/> to <paramref name="a"/>.
    /// </summary>
    public static double Cross(Point2d origin, Point2d a, Point2d b)
        => (a.X - origin.X) * (b.Y - origin.Y)
            - (a.Y - origin.Y) * (b.X - origin.X);

    /// <summary>Computes the centroid of the points.</summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="points"/> is empty.
    /// </exception>
    public static Point2d ComputeCentroid(ReadOnlySpan<Point2d> points)
    {
        ArgumentOutOfRangeException.ThrowIfZero(points.Length, nameof(points));

        var (sumX, sumY) = (points[0].X, points[0].Y);
        foreach (var point in points[1..])
        {
            sumX += point.X;
            sumY += point.Y;
        }
        return new(sumX / points.Length, sumY / points.Length);
    }

    public int CompareTo(Point2d other)
        => (X, Y).CompareTo((other.X, other.Y));
}
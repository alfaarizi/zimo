using System.Runtime.CompilerServices;

namespace Zimo.Core.Numerics;

/// <summary>Represents a point in 2D space.</summary>
/// <remarks>
/// Also represents a 2D vector, as .NET's Vector2 does. Points are ordered
/// lexicographically by X, then Y, for monotone chain hull construction.
/// Arithmetic is aggressively inlined, as in Unity.Mathematics, for hot loops
/// compiled ahead of time. Based on CGAL's Point_2.
/// </remarks>
public readonly record struct Point2d(double X, double Y) : IComparable<Point2d>
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point2d operator +(Point2d a, Point2d b)
        => new(a.X + b.X, a.Y + b.Y);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point2d operator -(Point2d a, Point2d b)
        => new(a.X - b.X, a.Y - b.Y);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point2d operator *(double scale, Point2d point)
        => new(scale * point.X, scale * point.Y);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point2d operator /(Point2d point, double divisor)
        => new(point.X / divisor, point.Y / divisor);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static double Dot(Point2d a, Point2d b)
        => a.X * b.X + a.Y * b.Y;

    /// <summary>
    /// Computes the signed 2D cross product. Positive when <paramref name="b"/>
    /// points to the left of <paramref name="a"/>.
    /// </summary>
    /// <remarks>Based on Box2D's b2Cross.</remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static double Cross(Point2d a, Point2d b)
        => a.X * b.Y - a.Y * b.X;

    public static double Distance(Point2d a, Point2d b)
        => (b - a).Length();

    /// <summary>
    /// Computes the signed 2D cross product of the vectors from
    /// <paramref name="origin"/> to <paramref name="a"/> and
    /// <paramref name="b"/>. Positive when <paramref name="b"/> lies to the
    /// left of the line from <paramref name="origin"/> to <paramref name="a"/>.
    /// </summary>
    public static double Cross(Point2d origin, Point2d a, Point2d b)
        => Cross(a - origin, b - origin);

    /// <summary>Computes the centroid of the points.</summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="points"/> is empty.
    /// </exception>
    public static Point2d ComputeCentroid(ReadOnlySpan<Point2d> points)
    {
        ArgumentOutOfRangeException.ThrowIfZero(points.Length, nameof(points));

        var sum = points[0];
        foreach (var point in points[1..])
            sum += point;
        return sum / points.Length;
    }

    /// <summary>Returns the length of the vector.</summary>
    public double Length()
        => Math.Sqrt(Dot(this, this));

    public int CompareTo(Point2d other)
        => X != other.X ? X.CompareTo(other.X) : Y.CompareTo(other.Y);
}
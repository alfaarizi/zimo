using System.Runtime.CompilerServices;

namespace Zimo.Core.Numerics;

/// <summary>Represents a point in 3D space.</summary>
/// <remarks>
/// Also represents a 3D vector, as .NET's Vector3 does. Arithmetic is
/// aggressively inlined, as in Unity.Mathematics, for hot loops compiled ahead
/// of time.
/// </remarks>
public readonly record struct Point3d(double X, double Y, double Z)
{
    public double this[Axis3d axis]
        => axis switch
        {
            Axis3d.X => X,
            Axis3d.Y => Y,
            _ => Z
        };

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point3d operator +(Point3d a, Point3d b)
        => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point3d operator -(Point3d a, Point3d b)
        => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point3d operator *(double scale, Point3d point)
        => new(scale * point.X, scale * point.Y, scale * point.Z);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point3d operator /(Point3d point, double divisor)
        => new(point.X / divisor, point.Y / divisor, point.Z / divisor);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static double Dot(Point3d a, Point3d b)
        => a.X * b.X + a.Y * b.Y + a.Z * b.Z;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Point3d Cross(Point3d a, Point3d b)
        => new(
            a.Y * b.Z - a.Z * b.Y,
            a.Z * b.X - a.X * b.Z,
            a.X * b.Y - a.Y * b.X);

    /// <summary>Computes the minimum and maximum coordinates along an axis.</summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="points"/> is empty.
    /// </exception>
    /// <remarks>
    /// Uses native min and max instructions, assuming non-NaN coordinates.
    /// Based on the C++ standard library's minmax.
    /// </remarks>
    public static (double Min, double Max) ComputeMinMax(
        ReadOnlySpan<Point3d> points,
        Axis3d axis)
    {
        ArgumentOutOfRangeException.ThrowIfZero(points.Length, nameof(points));

        var min = points[0][axis];
        var max = min;
        foreach (var point in points[1..])
        {
            min = double.MinNative(min, point[axis]);
            max = double.MaxNative(max, point[axis]);
        }
        return (min, max);
    }

    public double Length()
        => Math.Sqrt(Dot(this, this));

    public Point2d ToPoint2d()
        => new(X, Y);
}
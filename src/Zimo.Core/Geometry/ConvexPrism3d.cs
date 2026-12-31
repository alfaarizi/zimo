using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents a right prism with a convex footprint.</summary>
public readonly record struct ConvexPrism3d
{
    public ConvexPolygon2d Footprint { get; }

    /// <summary>Gets the minimum Z, in meters.</summary>
    public double MinZ { get; }

    /// <summary>Gets the maximum Z, in meters.</summary>
    public double MaxZ { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="ConvexPrism3d"/> struct.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="minZ"/> is greater than <paramref name="maxZ"/>.
    /// </exception>
    public ConvexPrism3d(
        ConvexPolygon2d footprint,
        double minZ,
        double maxZ)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(minZ, maxZ);

        Footprint = footprint;
        MinZ = minZ;
        MaxZ = maxZ;
    }

    /// <summary>Computes the smallest box that encloses the prism.</summary>
    public Aabb3d ComputeAabb()
    {
        var min = new Point3d(double.MaxValue, double.MaxValue, MinZ);
        var max = new Point3d(double.MinValue, double.MinValue, MaxZ);
        foreach (var (x, y) in Footprint.Vertices)
        {
            min = min with { X = Math.Min(min.X, x), Y = Math.Min(min.Y, y) };
            max = max with { X = Math.Max(max.X, x), Y = Math.Max(max.Y, y) };
        }
        return new(min, max);
    }
}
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
}
namespace Zimo.Core.Geometry;

/// <summary>Represents a right prism with a convex footprint.</summary>
public readonly record struct ConvexPrism
{
    public ConvexPolygon2d Footprint { get; }

    /// <summary>Gets the bottom height, in meters, positive up.</summary>
    public double BottomHeight { get; }

    /// <summary>Gets the top height, in meters, positive up.</summary>
    public double TopHeight { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="ConvexPrism"/> struct.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="bottomHeight"/> is greater than <paramref name="topHeight"/>.
    /// </exception>
    public ConvexPrism(
        ConvexPolygon2d footprint,
        double bottomHeight,
        double topHeight)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(bottomHeight, topHeight);

        Footprint = footprint;
        BottomHeight = bottomHeight;
        TopHeight = topHeight;
    }
}
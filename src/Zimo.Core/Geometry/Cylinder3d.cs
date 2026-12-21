using System.Runtime.CompilerServices;
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents an upright cylinder with a circular footprint.</summary>
public readonly record struct Cylinder3d
{
    public Circle2d Footprint { get; }

    /// <summary>Gets the bottom height, in meters, positive upward.</summary>
    public double BottomHeight { get; }

    /// <summary>Gets the top height, in meters, positive upward.</summary>
    public double TopHeight { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="Cylinder3d"/> struct.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="bottomHeight"/> is greater than <paramref name="topHeight"/>.
    /// </exception>
    public Cylinder3d(Circle2d footprint, double bottomHeight, double topHeight)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(bottomHeight, topHeight);

        Footprint = footprint;
        BottomHeight = bottomHeight;
        TopHeight = topHeight;
    }
    /// <summary>
    /// Tests whether the cylinders overlap or touch, with <paramref name="otherPose"/>
    /// expressed in this cylinder's frame.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool Intersects(in Cylinder3d other, in Pose2d otherPose)
    {
        if (TopHeight < other.BottomHeight || other.TopHeight < BottomHeight)
            return false;

        // Computes circle overlap directly.
        // calling Circle2d.Intersects was slower.
        var (x, y) = otherPose.TransformPoint(other.Footprint.Center);
        var deltaX = x - Footprint.Center.X;
        var deltaY = y - Footprint.Center.Y;
        var radiusSum = Footprint.Radius + other.Footprint.Radius;
        return deltaX * deltaX + deltaY * deltaY <= radiusSum * radiusSum;
    }
}
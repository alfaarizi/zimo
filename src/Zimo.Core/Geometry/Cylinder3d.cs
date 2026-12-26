using System.Runtime.CompilerServices;
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents an upright cylinder with a circular footprint.</summary>
public readonly record struct Cylinder3d
{
    public Circle2d Footprint { get; }

    /// <summary>Gets the minimum Z, in meters.</summary>
    public double MinZ { get; }

    /// <summary>Gets the maximum Z, in meters.</summary>
    public double MaxZ { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="Cylinder3d"/> struct.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="minZ"/> is greater than <paramref name="maxZ"/>.
    /// </exception>
    public Cylinder3d(Circle2d footprint, double minZ, double maxZ)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(minZ, maxZ);

        Footprint = footprint;
        MinZ = minZ;
        MaxZ = maxZ;
    }
    /// <summary>
    /// Tests whether the cylinders overlap or touch, with <paramref name="otherPose"/>
    /// expressed in this cylinder's frame.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool Intersects(in Cylinder3d other, in Pose2d otherPose)
    {
        if (MaxZ < other.MinZ || other.MaxZ < MinZ)
            return false;

        return Footprint.Intersects(other.Footprint with
        {
            Center = otherPose.TransformPoint(other.Footprint.Center)
        });
    }

    /// <summary>
    /// Tests whether the cylinder contains the prism, including its boundary.
    /// </summary>
    public bool Contains(in ConvexPrism3d prism)
    {
        if (prism.MinZ < MinZ || prism.MaxZ > MaxZ)
            return false;

        foreach (var vertex in prism.Footprint.Vertices)
            if (!Footprint.Contains(vertex))
                return false;
        return true;
    }
}
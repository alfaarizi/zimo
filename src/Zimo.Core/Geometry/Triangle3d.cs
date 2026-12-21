using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents a triangle in 3D space.</summary>
public readonly record struct Triangle3d(Point3d A, Point3d B, Point3d C)
{
    public Point3d ComputeCentroid()
        => (A + B + C) / 3;

    /// <summary>Computes the triangle normal scaled by its area.</summary>
    public Point3d ComputeAreaNormal()
        => Point3d.Cross(B - A, C - A) / 2;

    /// <summary>
    /// Computes the signed solid angle subtended by the triangle at a point.
    /// </summary>
    /// <remarks>Based on Van Oosterom and Strackee (1983).</remarks>
    public double ComputeSolidAngle(Point3d point)
    {
        // Uses scalar operations. The vector form was slower.
        var (aX, aY, aZ) = (A.X - point.X, A.Y - point.Y, A.Z - point.Z);
        var (bX, bY, bZ) = (B.X - point.X, B.Y - point.Y, B.Z - point.Z);
        var (cX, cY, cZ) = (C.X - point.X, C.Y - point.Y, C.Z - point.Z);
        var aLength = Math.Sqrt(aX * aX + aY * aY + aZ * aZ);
        var bLength = Math.Sqrt(bX * bX + bY * bY + bZ * bZ);
        var cLength = Math.Sqrt(cX * cX + cY * cY + cZ * cZ);
        var determinant = aX * (bY * cZ - bZ * cY)
            - aY * (bX * cZ - bZ * cX)
            + aZ * (bX * cY - bY * cX);
        var denominator = aLength * bLength * cLength
            + (aX * bX + aY * bY + aZ * bZ) * cLength
            + (aX * cX + aY * cY + aZ * cZ) * bLength
            + (bX * cX + bY * cY + bZ * cZ) * aLength;
        return 2 * Math.Atan2(determinant, denominator);
    }
}
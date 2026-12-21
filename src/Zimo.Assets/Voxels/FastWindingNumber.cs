using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets.Voxels;

using TriangleCluster = (
    Point3d Center,
    Point3d AreaNormal,
    double Radius,
    int FirstTriangleIndex,
    int TriangleCount);

/// <summary>
/// Computes generalized winding numbers for a triangle mesh.
/// </summary>
/// <remarks>
/// Sums signed triangle solid angles divided by 4 pi. For a closed, outward-oriented
/// mesh, the exact value is one inside and zero outside; open meshes may yield
/// fractional values. Distant clusters use dipole approximations. Based on Jacobson et
/// al. (2013), Van Oosterom and Strackee (1983), and Barill et al. (2018).
/// </remarks>
internal sealed class FastWindingNumber
{
    // Cluster cube edge length, in meters.
    private const double ClusterCubeSize = 0.5;

    // Approximates clusters beyond twice their radius.
    // Matches beta = 2 in Barill et al. (2018).
    private const double SquaredFarRadiusRatio = 4;

    // Stores triangles in cluster order for sequential access.
    private readonly Triangle3d[] _clusteredTriangles;
    private readonly TriangleCluster[] _clusters;

    public FastWindingNumber(TriangleMesh mesh)
    {
        // Groups triangles by the cube containing their centroid.
        var triangleCount = mesh.TriangleCount;
        var cubeKeys = new long[triangleCount];
        var triangleIndices = new int[triangleCount];
        for (var triangleIndex = 0; triangleIndex < triangleCount; triangleIndex++)
        {
            cubeKeys[triangleIndex]
                = ComputeCubeKey(mesh.GetTriangle(triangleIndex).ComputeCentroid());
            triangleIndices[triangleIndex] = triangleIndex;
        }
        // Sorts indices rather than triangles to reduce data movement.
        Array.Sort(cubeKeys, triangleIndices);
        _clusteredTriangles = new Triangle3d[triangleCount];
        for (var orderIndex = 0; orderIndex < triangleCount; orderIndex++)
            _clusteredTriangles[orderIndex]
                = mesh.GetTriangle(triangleIndices[orderIndex]);

        List<TriangleCluster> clusters = [];
        for (var clusterStart = 0; clusterStart < triangleCount;)
        {
            var clusterEnd = clusterStart + 1;
            while (clusterEnd < triangleCount
                && cubeKeys[clusterEnd] == cubeKeys[clusterStart])
                clusterEnd++;
            clusters.Add(CreateCluster(clusterStart, clusterEnd - clusterStart));
            clusterStart = clusterEnd;
        }
        _clusters = [.. clusters];

        // Packs offset cube indices into 21 bits each, 
        // grouping triangles by cube when sorted.
        static long ComputeCubeKey(Point3d point)
        {
            const int CubeIndexBitCount = 21;
            const long Offset = 1L << (CubeIndexBitCount - 1);
            const long Mask = (1L << CubeIndexBitCount) - 1;
            var cubeKey = 0L;
            for (var axis = Axis3d.X; axis <= Axis3d.Z; axis++)
            {
                var cubeIndex = (long)Math.Floor(point[axis] / ClusterCubeSize);
                cubeKey |= ((cubeIndex + Offset) & Mask)
                    << (CubeIndexBitCount * (int)axis);
            }
            return cubeKey;
        }

        // Computes the area-weighted center, summed area normal, and enclosing radius.
        TriangleCluster CreateCluster(
            int firstTriangleIndex,
            int clusterTriangleCount)
        {
            var triangles = _clusteredTriangles.AsSpan(
                firstTriangleIndex,
                clusterTriangleCount);
            Point3d center = default;
            Point3d areaNormal = default;
            var totalArea = 0.0;
            foreach (ref readonly var triangle in triangles)
            {
                var triangleAreaNormal = triangle.ComputeAreaNormal();
                var area = triangleAreaNormal.Length();
                areaNormal += triangleAreaNormal;
                center += area * triangle.ComputeCentroid();
                totalArea += area;
            }

            // Uses the first vertex as the center if all triangles are degenerate.
            center = totalArea > 0 ? center / totalArea : triangles[0].A;

            var squaredRadius = 0.0;
            foreach (ref readonly var triangle in triangles)
                foreach (var vertex in (ReadOnlySpan<Point3d>)[
                    triangle.A,
                    triangle.B,
                    triangle.C])
                {
                    var offset = vertex - center;
                    squaredRadius = Math.Max(
                        squaredRadius,
                        Point3d.Dot(offset, offset));
                }

            return (
                center,
                areaNormal,
                Math.Sqrt(squaredRadius),
                firstTriangleIndex,
                clusterTriangleCount);
        }
    }

    /// <summary>Computes the approximate winding number at a point in meters.</summary>
    public double Compute(Point3d point)
    {
        var solidAngle = 0.0;
        foreach (var cluster in _clusters)
        {
            var offset = cluster.Center - point;
            var squaredDistance = Point3d.Dot(offset, offset);
            if (squaredDistance
                > SquaredFarRadiusRatio * cluster.Radius * cluster.Radius)
            {
                solidAngle += Point3d.Dot(cluster.AreaNormal, offset)
                    / (squaredDistance * Math.Sqrt(squaredDistance));
                continue;
            }

            foreach (ref readonly var triangle in _clusteredTriangles.AsSpan(
                cluster.FirstTriangleIndex,
                cluster.TriangleCount))
                solidAngle += triangle.ComputeSolidAngle(point);
        }
        return solidAngle / (4 * Math.PI);
    }
}
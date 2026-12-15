namespace Zimo.Assets;

using Cluster = (
    double CenterX,
    double CenterY,
    double CenterZ,
    double AreaNormalX,
    double AreaNormalY,
    double AreaNormalZ,
    double Radius,
    int FirstIndex,
    int TriangleCount);

/// <summary>
/// Computes generalized winding numbers for a triangle mesh.
/// </summary>
/// <remarks>
/// Sums signed triangle solid angles divided by 4 pi.
/// For a consistently outward-oriented closed mesh, the exact value is
/// one inside and zero outside. Open meshes allow fractional values.
/// Distant triangle clusters are approximated as dipoles.
/// Based on Jacobson et al. (2013), Van Oosterom and Strackee (1983),
/// and Barill et al. (2018).
/// </remarks>
internal sealed class WindingNumber
{
    private const int ComponentsPerVertex = 3;
    private const int VerticesPerTriangle = 3;

    // Cluster cube edge length, in meters. Fastest tested on the Global 7500.
    private const double ClusterSize = 0.5;

    // Approximates clusters beyond twice their radius.
    // Matches β = 2 in Barill et al. (2018).
    private const double SquaredFarRadiusRatio = 4;

    private readonly double[] _positions;
    private readonly int[] _indices;
    private readonly int[] _triangleIndices;
    private readonly Cluster[] _clusters;

    /// <summary>
    /// Initializes a new instance of the <see cref="WindingNumber"/> class.
    /// </summary>
    /// <param name="positions">The interleaved x, y, z vertex coordinates.</param>
    /// <param name="indices">The vertex indices, three per triangle.</param>
    public WindingNumber(double[] positions, int[] indices)
    {
        _positions = positions;
        _indices = indices;

        // Groups triangles by the cube containing their centroid.
        var triangleCount = indices.Length / VerticesPerTriangle;
        var keys = new long[triangleCount];
        _triangleIndices = new int[triangleCount];
        for (var triangleIndex = 0; triangleIndex < triangleCount; triangleIndex++)
        {
            var (x, y, z) = (0.0, 0.0, 0.0);
            for (
                var cornerIndex = 0;
                cornerIndex < VerticesPerTriangle;
                cornerIndex++)
            {
                var vertex = GetVertex(triangleIndex, cornerIndex);
                x += vertex[0];
                y += vertex[1];
                z += vertex[2];
            }
            keys[triangleIndex] = ToKey(x / 3, y / 3, z / 3);
            _triangleIndices[triangleIndex] = triangleIndex;
        }
        Array.Sort(keys, _triangleIndices);

        List<Cluster> clusters = [];
        for (var start = 0; start < triangleCount;)
        {
            var end = start + 1;
            while (end < triangleCount && keys[end] == keys[start])
                end++;
            clusters.Add(CreateCluster(start, end - start));
            start = end;
        }
        _clusters = [.. clusters];
    }

    /// <summary>
    /// Computes the approximate winding number at the specified point, in meters.
    /// </summary>
    public double Compute(double x, double y, double z)
    {
        var solidAngle = 0.0;
        foreach (var cluster in _clusters)
        {
            var deltaX = cluster.CenterX - x;
            var deltaY = cluster.CenterY - y;
            var deltaZ = cluster.CenterZ - z;
            var squaredDistance
                = deltaX * deltaX + deltaY * deltaY + deltaZ * deltaZ;
            if (squaredDistance
                > SquaredFarRadiusRatio * cluster.Radius * cluster.Radius)
            {
                solidAngle += (cluster.AreaNormalX * deltaX
                        + cluster.AreaNormalY * deltaY
                        + cluster.AreaNormalZ * deltaZ)
                    / (squaredDistance * Math.Sqrt(squaredDistance));
                continue;
            }

            for (
                var index = cluster.FirstIndex;
                index < cluster.FirstIndex + cluster.TriangleCount;
                index++)
                solidAngle += ComputeSolidAngle(_triangleIndices[index], x, y, z);
        }
        return solidAngle / (4 * Math.PI);
    }

    private static long ToKey(double x, double y, double z)
    {
        // Packs three offset cube indices into 21 bits each.
        const long Offset = 1 << 20;
        const long Mask = (1 << 21) - 1;
        var cubeX = ((long)Math.Floor(x / ClusterSize) + Offset) & Mask;
        var cubeY = ((long)Math.Floor(y / ClusterSize) + Offset) & Mask;
        var cubeZ = ((long)Math.Floor(z / ClusterSize) + Offset) & Mask;
        return (cubeZ << 42) | (cubeY << 21) | cubeX;
    }

    // Computes the area-weighted center, summed area normal, and enclosing radius.
    private Cluster CreateCluster(int firstIndex, int triangleCount)
    {
        var (centerX, centerY, centerZ) = (0.0, 0.0, 0.0);
        var (normalX, normalY, normalZ) = (0.0, 0.0, 0.0);
        var totalArea = 0.0;
        for (var index = firstIndex; index < firstIndex + triangleCount; index++)
        {
            var triangleIndex = _triangleIndices[index];
            var a = GetVertex(triangleIndex, 0);
            var b = GetVertex(triangleIndex, 1);
            var c = GetVertex(triangleIndex, 2);
            var (abX, abY, abZ) = (b[0] - a[0], b[1] - a[1], b[2] - a[2]);
            var (acX, acY, acZ) = (c[0] - a[0], c[1] - a[1], c[2] - a[2]);
            var areaNormalX = (abY * acZ - abZ * acY) / 2;
            var areaNormalY = (abZ * acX - abX * acZ) / 2;
            var areaNormalZ = (abX * acY - abY * acX) / 2;
            var area = Math.Sqrt(areaNormalX * areaNormalX
                + areaNormalY * areaNormalY
                + areaNormalZ * areaNormalZ);
            normalX += areaNormalX;
            normalY += areaNormalY;
            normalZ += areaNormalZ;
            centerX += area * (a[0] + b[0] + c[0]) / 3;
            centerY += area * (a[1] + b[1] + c[1]) / 3;
            centerZ += area * (a[2] + b[2] + c[2]) / 3;
            totalArea += area;
        }

        // Uses the first vertex as the center if all triangles are degenerate.
        if (totalArea > 0)
            (centerX, centerY, centerZ)
                = (centerX / totalArea, centerY / totalArea, centerZ / totalArea);
        else
        {
            var vertex = GetVertex(_triangleIndices[firstIndex], 0);
            (centerX, centerY, centerZ) = (vertex[0], vertex[1], vertex[2]);
        }

        var squaredRadius = 0.0;
        for (var index = firstIndex; index < firstIndex + triangleCount; index++)
            for (
                var cornerIndex = 0;
                cornerIndex < VerticesPerTriangle;
                cornerIndex++)
            {
                var vertex = GetVertex(_triangleIndices[index], cornerIndex);
                var deltaX = vertex[0] - centerX;
                var deltaY = vertex[1] - centerY;
                var deltaZ = vertex[2] - centerZ;
                squaredRadius = Math.Max(
                    squaredRadius,
                    deltaX * deltaX + deltaY * deltaY + deltaZ * deltaZ);
            }

        return (
            centerX,
            centerY,
            centerZ,
            normalX,
            normalY,
            normalZ,
            Math.Sqrt(squaredRadius),
            firstIndex,
            triangleCount);
    }

    // Computes the signed solid angle subtended by a triangle at a point.
    // Based on Van Oosterom and Strackee (1983).
    private double ComputeSolidAngle(int triangleIndex, double x, double y, double z)
    {
        var a = GetVertex(triangleIndex, 0);
        var b = GetVertex(triangleIndex, 1);
        var c = GetVertex(triangleIndex, 2);
        var (aX, aY, aZ) = (a[0] - x, a[1] - y, a[2] - z);
        var (bX, bY, bZ) = (b[0] - x, b[1] - y, b[2] - z);
        var (cX, cY, cZ) = (c[0] - x, c[1] - y, c[2] - z);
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

    private ReadOnlySpan<double> GetVertex(int triangleIndex, int cornerIndex)
        => _positions.AsSpan(
            ComponentsPerVertex
                * _indices[VerticesPerTriangle * triangleIndex + cornerIndex],
            ComponentsPerVertex);
}
namespace Zimo.Assets.Tests;

using Point3d = (double X, double Y, double Z);

/// <summary>Provides small triangle meshes for tests.</summary>
internal static class Meshes
{
    /// <summary>
    /// Creates a box's faces, wound to face out, or in when
    /// <paramref name="isInward"/>, without the faces at the
    /// <paramref name="missingFaceIndices"/>.
    /// </summary>
    /// <remarks>
    /// Faces in the order -x, +x, -y, +y, -z, +z. In the scene frame +z is up.
    /// </remarks>
    internal static (double[] Positions, int[] Indices) CreateBox(
        Point3d min,
        Point3d max,
        bool isInward = false,
        params int[] missingFaceIndices)
    {
        List<double> positions = [];
        List<int> indices = [];
        for (var faceIndex = 0; faceIndex < 6; faceIndex++)
        {
            if (missingFaceIndices.Contains(faceIndex))
                continue;

            var axisIndex = faceIndex / 2;
            var isMax = faceIndex % 2 == 1;
            var uAxisIndex = (axisIndex + 1) % 3;
            var vAxisIndex = (axisIndex + 2) % 3;
            var corners = new Point3d[4];
            for (var cornerIndex = 0; cornerIndex < 4; cornerIndex++)
            {
                var corner = new double[3];
                corner[axisIndex] = isMax
                    ? GetComponent(max, axisIndex)
                    : GetComponent(min, axisIndex);
                corner[uAxisIndex] = cornerIndex is 1 or 2
                    ? GetComponent(max, uAxisIndex)
                    : GetComponent(min, uAxisIndex);
                corner[vAxisIndex] = cornerIndex >= 2
                    ? GetComponent(max, vAxisIndex)
                    : GetComponent(min, vAxisIndex);
                corners[cornerIndex] = (corner[0], corner[1], corner[2]);
            }

            // Wound so the normal points along the face's outward axis.
            var outward = (isMax ? 1 : -1) * (isInward ? -1 : 1);
            var normal = ComputeNormal(corners[0], corners[1], corners[2]);
            if (Math.Sign(GetComponent(normal, axisIndex)) != outward)
                Array.Reverse(corners);

            var firstVertexIndex = positions.Count / 3;
            foreach (var (x, y, z) in corners)
                positions.AddRange([x, y, z]);
            indices.AddRange(
            [
                firstVertexIndex,
                firstVertexIndex + 1,
                firstVertexIndex + 2,
                firstVertexIndex,
                firstVertexIndex + 2,
                firstVertexIndex + 3
            ]);
        }
        return ([.. positions], [.. indices]);
    }

    /// <summary>Joins meshes into one.</summary>
    internal static (double[] Positions, int[] Indices) Join(
        params (double[] Positions, int[] Indices)[] meshes)
    {
        List<double> positions = [];
        List<int> indices = [];
        foreach (var mesh in meshes)
        {
            var firstVertexIndex = positions.Count / 3;
            positions.AddRange(mesh.Positions);
            indices.AddRange(
                mesh.Indices.Select(index => firstVertexIndex + index));
        }
        return ([.. positions], [.. indices]);
    }

    private static double GetComponent(Point3d point, int axisIndex)
        => axisIndex switch
        {
            0 => point.X,
            1 => point.Y,
            _ => point.Z
        };

    private static Point3d ComputeNormal(Point3d a, Point3d b, Point3d c)
    {
        var (abX, abY, abZ) = (b.X - a.X, b.Y - a.Y, b.Z - a.Z);
        var (acX, acY, acZ) = (c.X - a.X, c.Y - a.Y, c.Z - a.Z);
        return (abY * acZ - abZ * acY, abZ * acX - abX * acZ, abX * acY - abY * acX);
    }
}
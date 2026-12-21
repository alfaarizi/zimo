using System.Runtime.InteropServices;
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>Represents a triangle mesh with vertices and triangle indices.</summary>
/// <param name="positions">The interleaved x, y, z vertex coordinates.</param>
/// <param name="indices">The vertex indices, three per triangle.</param>
/// <remarks>Based on Open3D's TriangleMesh.</remarks>
public readonly ref struct TriangleMesh(
    ReadOnlySpan<double> positions,
    ReadOnlySpan<int> indices)
{
    private readonly ReadOnlySpan<int> _indices = indices;

    public ReadOnlySpan<Point3d> Vertices { get; }
        = MemoryMarshal.Cast<double, Point3d>(positions);

    public int TriangleCount
        => _indices.Length / 3;

    public Triangle3d GetTriangle(int triangleIndex)
    {
        var vertexIndices = _indices.Slice(3 * triangleIndex, 3);
        return new(
            Vertices[vertexIndices[0]],
            Vertices[vertexIndices[1]],
            Vertices[vertexIndices[2]]);
    }
}
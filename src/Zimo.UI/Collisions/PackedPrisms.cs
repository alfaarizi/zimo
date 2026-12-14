using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.UI.Collisions;

/// <summary>
/// Packs convex prisms into doubles, to pass between .NET runtimes through
/// JavaScript.
/// </summary>
/// <remarks>
/// Each prism is its vertex count, its vertices as x and y, then its bottom and
/// top heights.
/// </remarks>
public static class PackedPrisms
{
    public static double[] Pack(IEnumerable<ConvexPrism> prisms)
        => [.. prisms.SelectMany(Pack)];

    public static List<ConvexPrism> Unpack(ReadOnlySpan<double> values)
    {
        List<ConvexPrism> prisms = [];
        Span<Point2d> vertices = stackalloc Point2d[ConvexPolygon2d.MaxVertexCount];
        var index = 0;
        while (index < values.Length)
        {
            var vertexCount = (int)values[index++];
            for (var vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++)
            {
                vertices[vertexIndex] = new(values[index], values[index + 1]);
                index += 2;
            }
            prisms.Add(new(
                new ConvexPolygon2d(vertices[..vertexCount]),
                values[index],
                values[index + 1]));
            index += 2;
        }
        return prisms;
    }

    private static IEnumerable<double> Pack(ConvexPrism prism)
    {
        yield return prism.Footprint.Vertices.Length;
        foreach (var vertex in prism.Footprint.Vertices)
        {
            yield return vertex.X;
            yield return vertex.Y;
        }
        yield return prism.BottomHeight;
        yield return prism.TopHeight;
    }
}
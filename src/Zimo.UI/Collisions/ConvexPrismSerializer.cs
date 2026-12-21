using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.UI.Collisions;

/// <summary>
/// Serializes convex prisms into doubles, to pass between .NET runtimes through
/// JavaScript.
/// </summary>
/// <remarks>
/// Each prism is its vertex count, its vertices as x and y, then its bottom and
/// top heights.
/// </remarks>
public static class ConvexPrismSerializer
{
    public static double[] Serialize(IEnumerable<ConvexPrism3d> prisms)
    {
        return [.. prisms.SelectMany(SerializePrism)];

        static IEnumerable<double> SerializePrism(ConvexPrism3d prism)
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

    public static List<ConvexPrism3d> Deserialize(ReadOnlySpan<double> values)
    {
        List<ConvexPrism3d> prisms = [];
        Span<Point2d> vertices = stackalloc Point2d[ConvexPolygon2d.MaxVertexCount];
        var valueIndex = 0;
        while (valueIndex < values.Length)
        {
            var vertexCount = (int)values[valueIndex++];
            for (var vertexIndex = 0; vertexIndex < vertexCount; vertexIndex++)
            {
                vertices[vertexIndex]
                    = new(values[valueIndex], values[valueIndex + 1]);
                valueIndex += 2;
            }
            prisms.Add(new(
                new ConvexPolygon2d(vertices[..vertexCount]),
                values[valueIndex],
                values[valueIndex + 1]));
            valueIndex += 2;
        }
        return prisms;
    }
}
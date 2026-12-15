using System.Runtime.InteropServices.JavaScript;
using System.Runtime.Versioning;
using Zimo.Assets;

namespace Zimo.UI.Collisions;

/// <summary>
/// The work that <c>collider-worker.js</c> runs off the UI thread, in a second
/// .NET runtime.
/// </summary>
[SupportedOSPlatform("browser")]
public static partial class ColliderWorker
{
    // The cell size and tolerance in meters, so every prism point lies within
    // about Tolerance + 2 CellSize of the solid, half CollisionBench's buffer.
    private const double CellSize = 0.05;
    private const double Tolerance = 0.05;

    /// <summary>
    /// Decomposes a mesh into convex prisms, packed as
    /// <see cref="PackedPrisms"/>.
    /// </summary>
    /// <param name="positions">
    /// The vertices, as x, y and z, in the model's frame.
    /// </param>
    /// <param name="indices">The triangles, as triples of vertex indices.</param>
    [JSExport]
    public static double[] DecomposeMesh(double[] positions, int[] indices)
        => PackedPrisms.Pack(PrismDecomposer.Decompose(
            SpanField.Rasterize(positions, indices, CellSize),
            Tolerance));
}
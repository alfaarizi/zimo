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
    // CollisionBench's aircraft settings, the cell size in meters.
    private const double CellSize = 0.1;
    private const int MaxPrismCount = 16;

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
        => PackedPrisms.Pack(GuillotineDecomposer.Decompose(
                Heightfield.Rasterize(positions, indices, CellSize),
                MaxPrismCount)
            .Prisms);
}
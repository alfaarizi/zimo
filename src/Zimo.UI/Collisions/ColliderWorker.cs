using System.Runtime.InteropServices.JavaScript;
using System.Runtime.Versioning;
using Zimo.Assets;

namespace Zimo.UI.Collisions;

/// <summary>
/// Builds colliders off the UI thread in a separate .NET runtime hosted by
/// <c>collider-worker.js</c>.
/// </summary>
[SupportedOSPlatform("browser")]
public static partial class ColliderWorker
{
    // Both values are in meters. The tolerance plus two cell widths
    // approximates half the CollisionBench buffer.
    private const double CellSize = 0.05;
    private const double Tolerance = 0.05;

    /// <summary>
    /// Decomposes a mesh into convex prisms off the UI thread.
    /// </summary>
    /// <param name="positions">
    /// Interleaved X, Y, and Z coordinates in the model frame.
    /// </param>
    /// <param name="indices">Three vertex indices per triangle.</param>
    /// <returns>
    /// Prisms encoded by <see cref="ConvexPrismSerializer"/>.
    /// </returns>
    [JSExport]
    public static double[] DecomposeMesh(double[] positions, int[] indices)
        => ConvexPrismSerializer.Serialize(
            ConvexPrismDecomposer.Decompose(
                new(positions, indices),
                CellSize,
                Tolerance));
}
using System.Runtime.InteropServices;
using System.Runtime.InteropServices.JavaScript;
using System.Runtime.Versioning;
using Zimo.Assets;
using Zimo.Core.Numerics;

namespace Zimo.UI.Collisions;

/// <summary>
/// The work that <c>collider-worker.js</c> runs off the UI thread, in a second
/// .NET runtime.
/// </summary>
[SupportedOSPlatform("browser")]
public static partial class ColliderWorker
{
    // Cell size and tolerance in meters, so every prism point lies within about
    // the tolerance plus 2 cells of the solid, half CollisionBench's buffer.
    private const double CellSize = 0.05;
    private const double Tolerance = 0.05;

    /// <summary>
    /// Decomposes a mesh into convex prisms, serialized by
    /// <see cref="ConvexPrismSerializer"/>.
    /// </summary>
    /// <param name="positions">
    /// The vertices, as x, y and z, in the model's frame.
    /// </param>
    /// <param name="indices">The triangles, as triples of vertex indices.</param>
    [JSExport]
    public static double[] DecomposeMesh(double[] positions, int[] indices)
        => ConvexPrismSerializer.Serialize(
            ConvexPrismDecomposer.Decompose(
                new(positions, indices),
                CellSize,
                Tolerance));

    /// <summary>
    /// Detects a mesh's landing gear, serialized by
    /// <see cref="LandingGearSerializer"/>.
    /// </summary>
    /// <param name="positions">
    /// The vertices, as x, y and z, in the model's frame.
    /// </param>
    [JSExport]
    public static double[] DetectLandingGear(double[] positions)
        => LandingGearSerializer.Serialize(
            LandingGear.TryDetect(
                MemoryMarshal.Cast<double, Point3d>(positions),
                out var landingGear)
                ? landingGear
                : null);
}
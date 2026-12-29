using System.Collections.ObjectModel;
using Zimo.Core.Geometry;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning.Vehicles;

/// <summary>Represents a towbar's visual model and collision geometry.</summary>
/// <param name="VisualMeshFilename">The URL identifying the visual mesh.</param>
/// <param name="Eye">
/// The cylinder in the towbar frame around the parts that may touch the hitch.
/// </param>
/// <param name="Head">
/// The cylinder in the towbar frame around the parts that may touch the towed
/// gear.
/// </param>
/// <remarks>
/// The towbar frame is at the hitch, facing the tug. The visual mesh is in it.
/// Based on MoveIt's LinkModel and CommonRoad's TrailerParameters.
/// </remarks>
public sealed record TowbarDescription(
    string VisualMeshFilename,
    Cylinder3d Eye,
    Cylinder3d Head)
{
    /// <summary>
    /// Gets or initializes the collision geometry in the towbar frame. A
    /// <see langword="null"/> value excludes the towbar from collision checks.
    /// </summary>
    public CompoundShape? CollisionShape
    {
        get;
        init
        {
            field = value;
            CouplingPrismIndices = value?.FindPrismsInside(Eye, Head)
                ?? ReadOnlySet<int>.Empty;
        }
    }

    /// <summary>
    /// Gets the indices of prisms fully contained in the eye or head cylinder.
    /// </summary>
    internal IReadOnlySet<int> CouplingPrismIndices { get; private init; }
        = ReadOnlySet<int>.Empty;
}
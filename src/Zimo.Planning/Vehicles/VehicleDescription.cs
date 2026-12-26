using System.Collections.ObjectModel;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Represents a vehicle's dimensions and limits, and the model that draws it.
/// </summary>
/// <remarks>
/// Based on URDF's visual mesh and links and MoveIt's robot description.
/// </remarks>
/// <param name="Info">The vehicle's dimensions and limits.</param>
/// <param name="VisualMeshFilename">The url that names the model's content.</param>
/// <param name="VisualMeshOrigin">
/// The model frame's pose in the vehicle's base link.
/// </param>
/// <param name="TowedGear">
/// The towed gear's collision cylinder in the base link, or
/// <see langword="null"/> for a tug.
/// </param>
public sealed record VehicleDescription<TInfo>(
    TInfo Info,
    string VisualMeshFilename,
    Pose2d VisualMeshOrigin,
    Cylinder3d? TowedGear = null)
{
    /// <summary>
    /// Gets or initializes the collision geometry in the model frame.
    /// A <see langword="null"/> value excludes the vehicle from collision checks.
    /// </summary>
    public CompoundShape? CollisionShape
    {
        get;
        init
        {
            field = value;
            TowedGearPrismIndices = FindTowedGearPrisms();

            IReadOnlySet<int> FindTowedGearPrisms()
            {
                if (value is not { Prisms: var prisms }
                    || TowedGear is not { Footprint: var footprint } towedGear)
                    return ReadOnlySet<int>.Empty;

                var modelTowedGear = new Cylinder3d(
                    footprint with
                    {
                        Center = VisualMeshOrigin.InverseTransformPoint(
                            footprint.Center)
                    },
                    towedGear.MinZ,
                    towedGear.MaxZ);
                return Enumerable.Range(0, prisms.Length)
                    .Where(prismIndex => modelTowedGear.Contains(
                        prisms[prismIndex]))
                    .ToHashSet();
            }
        }
    }

    /// <summary>
    /// Gets the indices of prisms fully contained in the towed gear cylinder.
    /// </summary>
    internal IReadOnlySet<int> TowedGearPrismIndices { get; private init; }
        = ReadOnlySet<int>.Empty;

    /// <summary>
    /// Gets the vehicle's base link pose from the <paramref name="modelPose"/>.
    /// </summary>
    public Pose2d GetVehiclePose(Pose2d modelPose)
        => modelPose.TransformPose(VisualMeshOrigin.InverseTransformPose(default));
}
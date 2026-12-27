using System.Collections.ObjectModel;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Represents a vehicle's geometry, kinematic limits, and visual model.
/// </summary>
/// <typeparam name="TInfo">
/// The type that defines the vehicle's geometry and kinematic limits.
/// </typeparam>
/// <param name="Info">The vehicle's geometry and kinematic limits.</param>
/// <param name="VisualMeshFilename">The URL identifying the visual mesh.</param>
/// <param name="VisualMeshOrigin">
/// The pose of the model frame relative to the vehicle's base link.
/// </param>
/// <param name="TowedGear">
/// The towed gear's collision cylinder in the base link frame, or
/// <see langword="null"/> for a tug.
/// </param>
/// <param name="Hitch">
/// The hitch's collision cylinder in the base link frame, or
/// <see langword="null"/> for aircraft.
/// </param>
/// <param name="Towbar">
/// The towbar's collision geometry in its local frame, or
/// <see langword="null"/> if absent. Its collision group contains the
/// parts that may touch the hitch or towed gear.
/// </param>
/// <remarks>
/// Based on URDF links, visual meshes, and MoveIt's robot description.
/// </remarks>
public sealed record VehicleDescription<TInfo>(
    TInfo Info,
    string VisualMeshFilename,
    Pose2d VisualMeshOrigin,
    Cylinder3d? TowedGear = null,
    Cylinder3d? Hitch = null,
    CollisionObject? Towbar = null)
{
    /// <summary>
    /// Gets or initializes the collision geometry in the model frame.
    /// </summary>
    /// <remarks>
    /// Prisms are split around the hitch, if present, to isolate it from the
    /// chassis. A <see langword="null"/> value excludes the vehicle from
    /// collision checks.
    /// </remarks>
    public CompoundShape? CollisionShape
    {
        get;
        init
        {
            field = value;
            CouplingPrismIndices = ReadOnlySet<int>.Empty;
            if (value is null
                || (Hitch ?? TowedGear) is not { Footprint: var footprint } coupling)
                return;

            var modelCoupling = new Cylinder3d(
                footprint with
                {
                    Center = VisualMeshOrigin.InverseTransformPoint(footprint.Center)
                },
                coupling.MinZ,
                coupling.MaxZ);
            // Split prisms that span both the hitch and the chassis.
            if (Hitch is not null)
                field = value = value.SplitAt(modelCoupling);
            CouplingPrismIndices = Enumerable.Range(0, value.Prisms.Length)
                .Where(prismIndex => modelCoupling.Contains(
                    value.Prisms[prismIndex]))
                .ToHashSet();
        }
    }

    /// <summary>
    /// Gets the indices of prisms fully contained in the hitch or towed gear
    /// cylinder.
    /// </summary>
    internal IReadOnlySet<int> CouplingPrismIndices { get; private init; }
        = ReadOnlySet<int>.Empty;

    /// <summary>Gets the vehicle's base link pose from the model pose.</summary>
    /// <param name="modelPose">
    /// The pose of the model frame in scene coordinates.
    /// </param>
    public Pose2d GetVehiclePose(Pose2d modelPose)
        => modelPose.TransformPose(VisualMeshOrigin.InverseTransformPose(default));
}
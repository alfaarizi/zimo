using Zimo.Core.Numerics;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Represents a vehicle's dimensions and limits, and the model that draws it.
/// </summary>
/// <remarks>Based on URDF's visual mesh and MoveIt's robot description.</remarks>
/// <param name="Info">The vehicle's dimensions and limits.</param>
/// <param name="VisualMeshFilename">The url that names the model's content.</param>
/// <param name="VisualMeshOrigin">
/// The model frame's pose in the vehicle's base link.
/// </param>
public sealed record VehicleDescription<TInfo>(
    TInfo Info,
    string VisualMeshFilename,
    Pose2d VisualMeshOrigin)
{
    /// <summary>
    /// Returns the base link pose of the vehicle whose model frame lies at
    /// <paramref name="modelPose"/>.
    /// </summary>
    public Pose2d GetVehiclePose(Pose2d modelPose)
        => modelPose.TransformPose(VisualMeshOrigin.InverseTransformPose(default));
}
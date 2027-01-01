using Zimo.Core.Numerics;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Represents the pose and articulation angles of a coupled vehicle.
/// </summary>
/// <param name="TugPose">The pose of the tug's base link.</param>
/// <param name="TowingAngle">
/// The towbar heading minus the aircraft heading, in radians. Without a towbar,
/// uses the tug heading instead.
/// </param>
/// <param name="TowbarAngle">
/// The tug heading minus the towbar heading, in radians. Zero without a towbar.
/// </param>
/// <remarks>
/// Positive angles follow the counterclockwise convention of
/// <see cref="Pose2d.Theta"/>.
/// </remarks>
public readonly record struct ArticulatedVehicleState(
    Pose2d TugPose,
    double TowingAngle,
    double TowbarAngle = 0);
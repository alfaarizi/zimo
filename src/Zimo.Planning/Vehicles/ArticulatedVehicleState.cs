using Zimo.Core.Numerics;

namespace Zimo.Planning.Vehicles;

/// <summary>Represents the state of an articulated vehicle.</summary>
/// <remarks>
/// Hitch angles follow the counterclockwise convention of
/// <see cref="Pose2d.Theta"/>.
/// </remarks>
/// <param name="TugPose">The pose of the tug's base link.</param>
/// <param name="TowingAngle">
/// The leading unit (tug or towbar) heading minus the aircraft heading,
/// in radians.
/// </param>
/// <param name="TowbarAngle">
/// The tug heading minus the towbar heading, in radians.
/// Zero for towbarless towing.
/// </param>
public readonly record struct ArticulatedVehicleState(
    Pose2d TugPose,
    double TowingAngle,
    double TowbarAngle = 0);
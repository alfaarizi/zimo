using Zimo.Core.Numerics;

namespace Zimo.UI.Planning;

/// <summary>
/// Represents a vehicle's drive handle, an arrow on the floor from the towed
/// gear, or where a tug holds it, which drags to drive the vehicle.
/// </summary>
/// <param name="Pose">
/// The handle's pose, at its start, heading straight ahead of the vehicle.
/// </param>
/// <param name="Length">The handle's length, in meters.</param>
/// <param name="MinAngle">
/// The most the handle turns clockwise from straight ahead, in radians, as
/// zero or less.
/// </param>
/// <param name="MaxAngle">
/// The most the handle turns counterclockwise from straight ahead, in
/// radians, as zero or more. Either way, this is an Ackermann tug's max steer
/// angle, an aircraft's max towing angle, or as far as a differential-drive tug
/// rotates in place.
/// </param>
/// <param name="CanRotateInPlace">
/// Whether the vehicle rotates in place to the handle's angle, rather than
/// steering by it.
/// </param>
internal readonly record struct DriveHandle(
    Pose2d Pose,
    double Length,
    double MinAngle,
    double MaxAngle,
    bool CanRotateInPlace);
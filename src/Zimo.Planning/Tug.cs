using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning;

/// <summary>Represents a tug in the planning scene.</summary>
/// <param name="Id">The unique identifier of the tug.</param>
/// <param name="Description">The tug's description.</param>
/// <param name="Pose">The pose of the tug's base link.</param>
/// <param name="TowbarAngle">
/// The tug heading minus the towbar heading, in radians.
/// Use zero for direct coupling.
/// </param>
/// <param name="TowedAircraftId">
/// The ID of the towed aircraft, or <see langword="null"/> if uncoupled.
/// </param>
/// <remarks>Based on OpenSCENARIO's Vehicle and its trailer.</remarks>
public sealed record Tug(
    string Id,
    VehicleDescription<TugInfo> Description,
    Pose2d Pose,
    double TowbarAngle = 0,
    string? TowedAircraftId = null)
{
    /// <summary>
    /// Gets the ID of the tug's towbar, or <see langword="null"/> without one.
    /// </summary>
    public string? TowbarId
        => Description.Towbar is null ? null : $"{Id}/towbar";

    /// <summary>
    /// Computes the towing angle relative to the aircraft heading.
    /// </summary>
    /// <param name="aircraft">The aircraft being towed.</param>
    /// <returns>
    /// The towbar heading minus the aircraft heading, normalized to [-pi, pi]
    /// radians. For direct coupling, use the tug heading instead.
    /// </returns>
    public double ComputeTowingAngle(Aircraft aircraft)
        => Pose2d.NormalizeAngle(Pose.Theta - TowbarAngle - aircraft.Pose.Theta);
}
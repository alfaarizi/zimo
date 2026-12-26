using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning;

/// <summary>Represents an aircraft in the planning scene.</summary>
/// <param name="Id">The unique identifier of the aircraft.</param>
/// <param name="Description">The aircraft's description.</param>
/// <param name="Pose">The pose of the aircraft's base link.</param>
public sealed record Aircraft(
    string Id,
    VehicleDescription<AircraftInfo> Description,
    Pose2d Pose);
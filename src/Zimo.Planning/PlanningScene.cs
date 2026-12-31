using System.Collections.ObjectModel;
using Zimo.Core.Numerics;
using Zimo.Planning.CollisionDetection;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning;

/// <summary>
/// Represents the obstacles, tugs, and aircraft in a planning scene.
/// </summary>
/// <remarks>Based on MoveIt's PlanningScene.</remarks>
public sealed class PlanningScene
{
    private readonly CollisionEnvironment _collisionEnvironment = new();

    /// <summary>Gets the obstacles by ID.</summary>
    public IReadOnlyDictionary<string, CollisionObject> CollisionObjectsById
    {
        get;
        private set;
    } = ReadOnlyDictionary<string, CollisionObject>.Empty;

    /// <summary>Gets the tugs by ID.</summary>
    public IReadOnlyDictionary<string, Tug> TugsById
    {
        get;
        private set;
    } = ReadOnlyDictionary<string, Tug>.Empty;

    /// <summary>Gets the aircraft by ID.</summary>
    public IReadOnlyDictionary<string, Aircraft> AircraftById
    {
        get;
        private set;
    } = ReadOnlyDictionary<string, Aircraft>.Empty;

    /// <summary>Replaces all obstacles, tugs, and aircraft in the scene.</summary>
    /// <param name="collisionObjects">The new set of obstacles.</param>
    /// <param name="tugs">
    /// The new set of tugs. Each towed aircraft is in <paramref name="aircraft"/>.
    /// </param>
    /// <param name="aircraft">The new set of aircraft.</param>
    public void Update(
        IEnumerable<CollisionObject> collisionObjects,
        IEnumerable<Tug> tugs,
        IEnumerable<Aircraft> aircraft)
    {
        CollisionObjectsById = collisionObjects.ToDictionary(
            collisionObject => collisionObject.Id,
            StringComparer.Ordinal);
        TugsById = tugs.ToDictionary(tug => tug.Id, StringComparer.Ordinal);
        AircraftById = aircraft.ToDictionary(
            oneAircraft => oneAircraft.Id,
            StringComparer.Ordinal);
    }

    /// <summary>Checks for collisions between objects in the scene.</summary>
    /// <returns>The intersecting prism indices for each colliding object.</returns>
    /// <remarks>
    /// A coupled tug's hitch may touch the towed gear of its aircraft.
    /// An uncoupled tug's hitch may touch the towed gear of any uncoupled aircraft.
    /// With a towbar, its head may touch the gear instead, and its eye the hitch.
    /// </remarks>
    public CollisionResult CheckCollision()
    {
        // Group the towed gear of all uncoupled aircraft under a reserved empty ID.
        const string UntowedGroupId = "";

        List<CollisionObject> collisionObjects = [.. CollisionObjectsById.Values];
        HashSet<string> towedAircraftIds = new(StringComparer.Ordinal);
        foreach (var tug in TugsById.Values)
        {
            var (id, description, pose, towbarAngle, aircraftId) = tug;
            var filteredGroupId = aircraftId ?? UntowedGroupId;
            if (description.Towbar is { } towbar && tug.TowbarId is { } towbarId)
            {
                if (towbar.CollisionShape is { } towbarShape)
                    collisionObjects.Add(new(
                        towbarId,
                        towbarShape,
                        description.Info.GetTowbarPose(pose, towbarAngle),
                        towbarId,
                        towbar.CouplingPrismIndices,
                        filteredGroupId));
                filteredGroupId = towbarId;
            }
            AddVehicle(
                id,
                description,
                pose,
                filteredCollisionGroupId: filteredGroupId);
            if (aircraftId is not null)
                towedAircraftIds.Add(aircraftId);
        }
        foreach (var (id, description, pose) in AircraftById.Values)
            AddVehicle(
                id,
                description,
                pose,
                collisionGroupId: towedAircraftIds.Contains(id)
                    ? id
                    : UntowedGroupId);
        return _collisionEnvironment.CheckCollision([.. collisionObjects]);

        void AddVehicle<TInfo>(
            string id,
            VehicleDescription<TInfo> description,
            Pose2d pose,
            string? collisionGroupId = null,
            string? filteredCollisionGroupId = null)
        {
            if (description.CollisionShape is { } shape)
                collisionObjects.Add(new(
                    id,
                    shape,
                    pose.TransformPose(description.VisualMeshOrigin),
                    collisionGroupId,
                    description.CouplingPrismIndices,
                    filteredCollisionGroupId));
        }
    }
}
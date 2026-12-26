using Zimo.Core.Numerics;

namespace Zimo.Planning.CollisionDetection;

/// <summary>
/// Represents an object's collision geometry, pose, and optional collision filters.
/// </summary>
/// <param name="Id">The object's unique ID in the scene.</param>
/// <param name="Shape">The object's collision geometry.</param>
/// <param name="Pose">The pose of the object's shape in scene coordinates.</param>
/// <param name="CollisionGroupId">
/// The ID of the collision group assigned to some of this object's prisms, if any.
/// </param>
/// <param name="CollisionGroupPrismIndices">
/// The indices of this object's prisms that belong to the collision group.
/// </param>
/// <param name="FilteredCollisionGroupId">
/// The ID of the group whose prisms are allowed to touch this object's group
/// without causing a collision, if any.
/// </param>
/// <remarks>
/// Based on FCL's CollisionObject, MoveIt's World::Object, and OpenUSD's
/// collision groups.
/// </remarks>
public sealed record CollisionObject(
    string Id,
    CompoundShape Shape,
    Pose2d Pose,
    string? CollisionGroupId = null,
    IReadOnlySet<int>? CollisionGroupPrismIndices = null,
    string? FilteredCollisionGroupId = null);
using Zimo.Core.Numerics;

namespace Zimo.Planning.CollisionDetection;

/// <summary>Represents a collision shape at a pose in the scene.</summary>
/// <param name="Id">The unique identifier of the object.</param>
/// <param name="Shape">The object's collision geometry.</param>
/// <param name="Pose">The pose of the shape in scene coordinates.</param>
/// <param name="TouchLinkObjectId">
/// The ID of the object with a link that this object may touch, if any.
/// </param>
/// <param name="TouchLinkPrismIndices">The prism indices of that link.</param>
/// <remarks>
/// Based on FCL's CollisionObject and MoveIt's World::Object and touch links.
/// </remarks>
public sealed record CollisionObject(
    string Id,
    CompoundShape Shape,
    Pose2d Pose,
    string? TouchLinkObjectId = null,
    IReadOnlySet<int>? TouchLinkPrismIndices = null);
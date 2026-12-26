namespace Zimo.Planning.CollisionDetection;

/// <summary>Represents the collisions detected in a scene.</summary>
/// <param name="CollidingPrismIndicesById">
/// The intersecting prism indices for each colliding object, keyed by ID.
/// Objects appear in scene order, with each array sorted in ascending order.
/// </param>
/// <remarks>Based on MoveIt's CollisionResult.</remarks>
public sealed record CollisionResult(
    IReadOnlyDictionary<string, int[]> CollidingPrismIndicesById)
{
    /// <summary>Gets a value indicating whether any objects collide.</summary>
    public bool IsCollision
        => CollidingPrismIndicesById.Count > 0;
}
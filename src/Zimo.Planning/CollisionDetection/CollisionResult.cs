namespace Zimo.Planning.CollisionDetection;

/// <summary>Represents the result of a collision check.</summary>
/// <param name="CollidingPrismIndicesById">
/// The indices of intersecting prisms for each colliding object, keyed by ID.
/// Objects follow scene order, and prism indices are sorted in ascending order.
/// </param>
/// <remarks>Based on MoveIt's CollisionResult.</remarks>
public sealed record CollisionResult(
    IReadOnlyDictionary<string, int[]> CollidingPrismIndicesById)
{
    /// <summary>Gets a value indicating whether any objects collide.</summary>
    public bool IsCollision
        => CollidingPrismIndicesById.Count > 0;
}
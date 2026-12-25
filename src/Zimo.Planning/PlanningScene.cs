using System.Collections.ObjectModel;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning;

/// <summary>Represents the world in motion planning.</summary>
/// <remarks>Based on MoveIt's PlanningScene.</remarks>
public sealed class PlanningScene
{
    private readonly CollisionEnvironment _collisionEnvironment = new();

    /// <summary>Gets the collision objects by ID.</summary>
    public IReadOnlyDictionary<string, CollisionObject> CollisionObjectsById
    {
        get;
        private set;
    } = ReadOnlyDictionary<string, CollisionObject>.Empty;

    /// <summary>Replaces all collision objects in the scene.</summary>
    /// <param name="collisionObjects">The new set of collision objects.</param>
    public void Update(IEnumerable<CollisionObject> collisionObjects)
        => CollisionObjectsById = collisionObjects.ToDictionary(
            collisionObject => collisionObject.Id,
            StringComparer.Ordinal);

    /// <summary>Checks for collisions between objects in the scene.</summary>
    /// <returns>The colliding objects and their intersecting prisms.</returns>
    public CollisionResult CheckCollision()
        => _collisionEnvironment.CheckCollision(CollisionObjectsById.Values);
}
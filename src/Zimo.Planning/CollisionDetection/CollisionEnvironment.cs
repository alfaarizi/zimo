namespace Zimo.Planning.CollisionDetection;

/// <summary>Detects collisions between objects in a scene.</summary>
/// <remarks>
/// Rechecks only pairs involving an object that has changed since the
/// previous check. Based on MoveIt's CollisionEnv and Box2D's persistent
/// contacts.
/// </remarks>
internal sealed class CollisionEnvironment
{
    // Objects from the previous collision check.
    private Dictionary<string, CollisionObject> _lastObjectsById
        = new(StringComparer.Ordinal);

    // Cached prism indices for colliding pairs only.
    private readonly Dictionary<
        (string Id, string OtherId),
        (HashSet<int> PrismIndices, HashSet<int> OtherPrismIndices)>
        _collidingPrismIndicesByPair = [];

    /// <summary>Finds all intersecting prisms across collision objects.</summary>
    /// <param name="collisionObjects">The objects to check.</param>
    /// <returns>The indices of intersecting prisms by object ID.</returns>
    public CollisionResult CheckCollision(
        IEnumerable<CollisionObject> collisionObjects)
    {
        var objectsById = collisionObjects.ToDictionary(
            collisionObject => collisionObject.Id,
            StringComparer.Ordinal);
        // Identify added, removed, moved, or reshaped objects.
        HashSet<string> changedIds = new(StringComparer.Ordinal);
        foreach (var (id, collisionObject) in objectsById)
            if (_lastObjectsById.GetValueOrDefault(id) != collisionObject)
                changedIds.Add(id);
        foreach (var id in _lastObjectsById.Keys)
            if (!objectsById.ContainsKey(id))
                changedIds.Add(id);
        _lastObjectsById = objectsById;

        // Discard cached results for pairs involving changed objects.
        foreach (var pair in _collidingPrismIndicesByPair.Keys)
            if (changedIds.Contains(pair.Id) || changedIds.Contains(pair.OtherId))
                _collidingPrismIndicesByPair.Remove(pair);
        foreach (var id in changedIds)
        {
            if (!objectsById.TryGetValue(id, out var changedObject))
                continue;

            // If both objects changed, check the pair only from the smaller ID.
            foreach (var (otherId, otherObject) in objectsById)
                if (otherId != id
                    && !(changedIds.Contains(otherId)
                        && string.CompareOrdinal(otherId, id) < 0))
                    CheckPair(changedObject, otherObject);
        }

        Dictionary<string, HashSet<int>> prismIndicesById
            = new(StringComparer.Ordinal);
        foreach (var ((id, otherId), (prismIndices, otherPrismIndices))
            in _collidingPrismIndicesByPair)
        {
            AddPrismIndices(id, prismIndices);
            AddPrismIndices(otherId, otherPrismIndices);
        }
        // Preserve scene order and sort prism indices for consistent serialization.
        return new(objectsById.Keys
            .Where(prismIndicesById.ContainsKey)
            .ToDictionary(
                id => id,
                id => prismIndicesById[id].Order().ToArray()));

        void CheckPair(CollisionObject collisionObject, CollisionObject otherObject)
        {
            HashSet<int> prismIndices = [];
            HashSet<int> otherPrismIndices = [];
            collisionObject.Shape.FindIntersections(
                collisionObject.Pose,
                otherObject.Shape,
                otherObject.Pose,
                prismIndices,
                otherPrismIndices);
            if (prismIndices.Count > 0)
                _collidingPrismIndicesByPair[(collisionObject.Id, otherObject.Id)]
                    = (prismIndices, otherPrismIndices);
        }

        void AddPrismIndices(string id, HashSet<int> prismIndices)
        {
            if (!prismIndicesById.TryGetValue(id, out var allPrismIndices))
                prismIndicesById[id] = allPrismIndices = [];
            allPrismIndices.UnionWith(prismIndices);
        }
    }
}
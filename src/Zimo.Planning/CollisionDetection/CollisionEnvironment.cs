namespace Zimo.Planning.CollisionDetection;

/// <summary>Detects collisions between objects in the scene.</summary>
/// <remarks>
/// Reuses results for pairs of unchanged objects. Based on MoveIt's
/// CollisionEnv and Box2D's persistent contacts.
/// </remarks>
internal sealed class CollisionEnvironment
{
    // Objects from the previous collision check.
    private Dictionary<string, CollisionObject> _lastObjectsById
        = new(StringComparer.Ordinal);

    // Cached colliding pairs only.
    private readonly List<Contact> _contacts = [];

    /// <summary>Finds all intersecting prisms across collision objects.</summary>
    /// <param name="collisionObjects">The objects to check.</param>
    /// <returns>The intersecting prism indices for each colliding object.</returns>
    public CollisionResult CheckCollision(
        IReadOnlyCollection<CollisionObject> collisionObjects)
    {
        Dictionary<string, CollisionObject> objectsById
            = new(collisionObjects.Count, StringComparer.Ordinal);
        // Unchanged objects were checked with each other before.
        List<CollisionObject> checkedObjects = [];
        List<CollisionObject> changedObjects = [];
        foreach (var collisionObject in collisionObjects)
        {
            objectsById.Add(collisionObject.Id, collisionObject);
            var isChanged = _lastObjectsById.GetValueOrDefault(collisionObject.Id)
                != collisionObject;
            (isChanged ? changedObjects : checkedObjects).Add(collisionObject);
        }
        _lastObjectsById = objectsById;

        // Discard contacts involving changed or removed objects.
        _contacts.RemoveAll(contact =>
            objectsById.GetValueOrDefault(contact.Object.Id) != contact.Object
                || objectsById.GetValueOrDefault(contact.OtherObject.Id)
                    != contact.OtherObject);
        // Reused until a pair collides, as most pairs are far apart.
        HashSet<int> prismIndices = [];
        HashSet<int> otherPrismIndices = [];
        foreach (var changedObject in changedObjects)
        {
            foreach (var checkedObject in checkedObjects)
                CheckPair(changedObject, checkedObject);
            checkedObjects.Add(changedObject);
        }

        Dictionary<string, HashSet<int>> prismIndicesById
            = new(StringComparer.Ordinal);
        foreach (var contact in _contacts)
        {
            AddPrismIndices(contact.Object.Id, contact.PrismIndices);
            AddPrismIndices(contact.OtherObject.Id, contact.OtherPrismIndices);
        }
        // Preserve scene order and sort prism indices for consistent serialization.
        return new(objectsById.Keys
            .Where(prismIndicesById.ContainsKey)
            .ToDictionary(
                id => id,
                id => prismIndicesById[id].Order().ToArray()));

        void CheckPair(CollisionObject collisionObject, CollisionObject otherObject)
        {
            var areGroupsFiltered
                = collisionObject.CollisionGroupId is { } groupId
                        && groupId == otherObject.FilteredCollisionGroupId
                    || otherObject.CollisionGroupId is { } otherGroupId
                        && otherGroupId == collisionObject.FilteredCollisionGroupId;
            collisionObject.Shape.FindIntersections(
                collisionObject.Pose,
                otherObject.Shape,
                otherObject.Pose,
                prismIndices,
                otherPrismIndices,
                collisionObject.CollisionGroupPrismIndices,
                areGroupsFiltered
                    ? otherObject.CollisionGroupPrismIndices
                    : null);
            if (prismIndices.Count > 0)
            {
                _contacts.Add(new(
                    collisionObject,
                    otherObject,
                    prismIndices,
                    otherPrismIndices));
                (prismIndices, otherPrismIndices) = ([], []);
            }
        }

        void AddPrismIndices(string id, HashSet<int> contactPrismIndices)
        {
            if (!prismIndicesById.TryGetValue(id, out var allPrismIndices))
                prismIndicesById[id] = allPrismIndices = [];
            allPrismIndices.UnionWith(contactPrismIndices);
        }
    }

    // Two colliding objects and the indices of their intersecting prisms.
    private sealed record Contact(
        CollisionObject Object,
        CollisionObject OtherObject,
        HashSet<int> PrismIndices,
        HashSet<int> OtherPrismIndices);
}
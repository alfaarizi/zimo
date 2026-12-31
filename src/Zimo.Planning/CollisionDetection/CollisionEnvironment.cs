using System.Collections;
using System.Collections.Immutable;
using System.Numerics;

namespace Zimo.Planning.CollisionDetection;

/// <summary>Detects collisions between objects in the scene.</summary>
/// <remarks>
/// Reuses results for pairs of unchanged objects. Based on MoveIt's
/// CollisionEnv and Box2D's persistent contacts.
/// </remarks>
internal sealed class CollisionEnvironment
{
    // Objects from the previous collision check.
    private ImmutableArray<CollisionObject> _lastObjects = [];

    // Cached contacts between colliding objects.
    private readonly List<Contact> _contacts = [];

    // Reused until a contact is added or removed.
    private CollisionResult _lastResult = new(new Dictionary<string, int[]>());

    /// <summary>Finds all intersecting prisms across collision objects.</summary>
    /// <param name="collisionObjects">The objects to check.</param>
    /// <returns>The intersecting prism indices for each colliding object.</returns>
    public CollisionResult CheckCollision(
        ImmutableArray<CollisionObject> collisionObjects)
    {
        // Discard contacts involving changed or removed objects.
        var changedContactCount = _contacts.RemoveAll(contact =>
            IsChanged(contact.ObjectIndex)
                || IsChanged(contact.OtherObjectIndex));
        // Check each changed object against all unchanged objects and earlier
        // changed objects so each pair is tested only once.
        for (
            var objectIndex = 0;
            objectIndex < collisionObjects.Length;
            objectIndex++)
        {
            if (!IsChanged(objectIndex))
                continue;

            for (
                var otherObjectIndex = 0;
                otherObjectIndex < collisionObjects.Length;
                otherObjectIndex++)
                if (otherObjectIndex < objectIndex || !IsChanged(otherObjectIndex))
                    CheckPair(objectIndex, otherObjectIndex);
        }
        _lastObjects = collisionObjects;

        if (changedContactCount == 0)
            return _lastResult;

        var prismIndicesByObject = new BitArray?[collisionObjects.Length];
        foreach (var contact in _contacts)
        {
            AddPrismIndices(contact.ObjectIndex, contact.PrismIndices);
            AddPrismIndices(contact.OtherObjectIndex, contact.OtherPrismIndices);
        }
        Dictionary<string, int[]> collidingPrismIndicesById = [];
        for (
            var objectIndex = 0;
            objectIndex < collisionObjects.Length;
            objectIndex++)
            if (prismIndicesByObject[objectIndex] is { } prismIndices)
                collidingPrismIndicesById.Add(
                    collisionObjects[objectIndex].Id,
                    ToSortedArray(prismIndices));
        return _lastResult = new(collidingPrismIndicesById);

        bool IsChanged(int objectIndex)
            => objectIndex >= Math.Min(_lastObjects.Length, collisionObjects.Length)
                || _lastObjects[objectIndex] != collisionObjects[objectIndex];

        void CheckPair(int objectIndex, int otherObjectIndex)
        {
            var collisionObject = collisionObjects[objectIndex];
            var otherObject = collisionObjects[otherObjectIndex];
            var areGroupsFiltered
                = collisionObject.CollisionGroupId is { } groupId
                        && groupId == otherObject.FilteredCollisionGroupId
                    || otherObject.CollisionGroupId is { } otherGroupId
                        && otherGroupId == collisionObject.FilteredCollisionGroupId;
            if (collisionObject.Shape.FindIntersections(
                    collisionObject.Pose,
                    otherObject.Shape,
                    otherObject.Pose,
                    collisionObject.CollisionGroupPrismIndices,
                    areGroupsFiltered
                        ? otherObject.CollisionGroupPrismIndices
                        : null)
                is not var (prismIndices, otherPrismIndices))
                return;

            changedContactCount++;
            _contacts.Add(new(
                objectIndex,
                otherObjectIndex,
                prismIndices,
                otherPrismIndices));
        }

        void AddPrismIndices(int objectIndex, BitArray prismIndices)
            => (prismIndicesByObject[objectIndex] ??= new(prismIndices.Length))
                .Or(prismIndices);

        // Extract set bits in ascending order, skipping empty words.
        static int[] ToSortedArray(BitArray prismIndices)
        {
            const int BitsPerWord = 32;
            var words = new int[(prismIndices.Length - 1) / BitsPerWord + 1];
            prismIndices.CopyTo(words, 0);
            List<int> sortedPrismIndices = [];
            for (var wordIndex = 0; wordIndex < words.Length; wordIndex++)
                for (var word = words[wordIndex]; word != 0; word &= word - 1)
                    sortedPrismIndices.Add(
                        BitsPerWord * wordIndex
                            + BitOperations.TrailingZeroCount(word));
            return [.. sortedPrismIndices];
        }
    }

    // A colliding pair and the intersecting prisms of each object as bit arrays.
    private sealed record Contact(
        int ObjectIndex,
        int OtherObjectIndex,
        BitArray PrismIndices,
        BitArray OtherPrismIndices);
}
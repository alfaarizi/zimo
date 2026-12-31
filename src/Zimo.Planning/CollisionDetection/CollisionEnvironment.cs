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
    private ImmutableArray<CollisionObject> _lastCheckedObjects = [];

    // Cached contacts between colliding objects.
    private readonly List<Contact> _contacts = [];

    // Reused until a contact is added or removed.
    private CollisionResult _lastCollisionResult
        = new(new Dictionary<string, int[]>());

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
        _lastCheckedObjects = collisionObjects;

        if (changedContactCount == 0)
            return _lastCollisionResult;

        var prismBitsByObject = new BitArray?[collisionObjects.Length];
        foreach (var contact in _contacts)
        {
            AddPrismBits(contact.ObjectIndex, contact.PrismBits);
            AddPrismBits(contact.OtherObjectIndex, contact.OtherPrismBits);
        }
        Dictionary<string, int[]> collidingPrismIndicesById = [];
        for (
            var objectIndex = 0;
            objectIndex < collisionObjects.Length;
            objectIndex++)
            if (prismBitsByObject[objectIndex] is { } prismBits)
                collidingPrismIndicesById.Add(
                    collisionObjects[objectIndex].Id,
                    ToSortedIndices(prismBits));
        return _lastCollisionResult = new(collidingPrismIndicesById);

        bool IsChanged(int objectIndex)
            => objectIndex
                    >= Math.Min(_lastCheckedObjects.Length, collisionObjects.Length)
                || _lastCheckedObjects[objectIndex] != collisionObjects[objectIndex];

        void CheckPair(int objectIndex, int otherObjectIndex)
        {
            var collisionObject = collisionObjects[objectIndex];
            var otherObject = collisionObjects[otherObjectIndex];
            var areGroupsFiltered
                = collisionObject.CollisionGroupId is { } groupId
                        && groupId == otherObject.FilteredCollisionGroupId
                    || otherObject.CollisionGroupId is { } otherGroupId
                        && otherGroupId == collisionObject.FilteredCollisionGroupId;
            if (collisionObject.Shape.FindIntersectingPrisms(
                    collisionObject.Pose,
                    otherObject.Shape,
                    otherObject.Pose,
                    collisionObject.CollisionGroupPrismIndices,
                    areGroupsFiltered
                        ? otherObject.CollisionGroupPrismIndices
                        : null)
                is not var (prismBits, otherPrismBits))
                return;

            changedContactCount++;
            _contacts.Add(new(
                objectIndex,
                otherObjectIndex,
                prismBits,
                otherPrismBits));
        }

        void AddPrismBits(int objectIndex, BitArray prismBits)
            => (prismBitsByObject[objectIndex] ??= new(prismBits.Length))
                .Or(prismBits);

        // Extract set bits in ascending order, skipping empty words.
        static int[] ToSortedIndices(BitArray prismBits)
        {
            const int BitsPerWord = 32;
            var words = new int[(prismBits.Length - 1) / BitsPerWord + 1];
            prismBits.CopyTo(words, 0);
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
        BitArray PrismBits,
        BitArray OtherPrismBits);
}
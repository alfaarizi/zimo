using Zimo.Assets;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Visualization;

namespace Zimo.UI.Collisions;

using ModelColliders = (ColliderTree Tree, Point2d Center);
using PlacedCollider = (
    string Id,
    ColliderTree Tree,
    Pose2d Pose,
    Circle2d BoundingCircle);
using PairHits = (int[] Hits, int[] OtherHits);

/// <summary>
/// The collider of each model, by url, and which prisms in a scene intersect
/// another object's.
/// </summary>
/// <remarks>
/// Only prisms collide, since only they have heights. Based on physics
/// engines, which skip objects without a collider.
/// </remarks>
public sealed class CollisionModel
{
    private readonly Dictionary<string, ModelColliders> _models
        = new(StringComparer.Ordinal);

    // The last check's colliders, and the hits of each pair of them that
    // collide, so the next check redoes only the pairs of changed colliders.
    private Dictionary<string, PlacedCollider> _lastColliders
        = new(StringComparer.Ordinal);
    private readonly Dictionary<(string Id, string OtherId), PairHits> _pairHits
        = [];

    /// <summary>Incremented when a model's collider is set.</summary>
    public long Version { get; private set; }

    /// <summary>
    /// Sets the collider of the model at <paramref name="url"/>, its prisms'
    /// tree in the model's frame, and the point of that frame drawn at its box's
    /// center.
    /// </summary>
    public void SetCollider(string url, ColliderTree tree, Point2d center)
    {
        _models[url] = (tree, center);
        Version++;
    }

    /// <summary>
    /// Finds, by the id of each object in <paramref name="scene"/> that draws
    /// prisms, the indices of those that intersect another object's.
    /// </summary>
    public Dictionary<string, int[]> FindCollisions(Scene scene)
    {
        Dictionary<string, PlacedCollider> colliders = new(StringComparer.Ordinal);
        foreach (var (id, box, style) in scene.Boxes)
        {
            // A model on a flat box is not drawn.
            if (style is not { Model: { } url, Display: ModelDisplay.Prisms }
                || box.HalfLength == 0
                || box.HalfWidth == 0
                || !_models.TryGetValue(url.OriginalString, out var model))
                continue;

            // The model's center sits on the box's.
            var origin = box.Pose.TransformPoint(
                new(-model.Center.X, -model.Center.Y));
            var pose = box.Pose with { X = origin.X, Y = origin.Y };
            var boundingCircle = model.Tree.BoundingCircle with
            {
                Center = pose.TransformPoint(model.Tree.BoundingCircle.Center)
            };
            colliders[id] = (id, model.Tree, pose, boundingCircle);
        }

        HashSet<string> changedIds = new(StringComparer.Ordinal);
        foreach (var (id, collider) in colliders)
            if (!_lastColliders.TryGetValue(id, out var lastCollider)
                || lastCollider != collider)
                changedIds.Add(id);
        foreach (var id in _lastColliders.Keys)
            if (!colliders.ContainsKey(id))
                changedIds.Add(id);
        foreach (var pair in _pairHits.Keys)
            if (changedIds.Contains(pair.Id) || changedIds.Contains(pair.OtherId))
                _pairHits.Remove(pair);

        foreach (var id in changedIds)
        {
            if (!colliders.TryGetValue(id, out var collider))
                continue;

            // Each pair once, by its earlier id when both changed.
            foreach (var other in colliders.Values)
                if (other.Id != id
                    && !(changedIds.Contains(other.Id)
                        && string.CompareOrdinal(other.Id, id) < 0))
                    CheckPair(collider, other);
        }
        _lastColliders = colliders;

        Dictionary<string, List<int>> hits = new(StringComparer.Ordinal);
        foreach (var ((id, otherId), (pairHits, otherPairHits)) in _pairHits)
        {
            AddHits(id, pairHits);
            AddHits(otherId, otherPairHits);
        }
        // In scene order, so an unchanged result serializes the same.
        return colliders.Keys
            .Where(hits.ContainsKey)
            .ToDictionary(id => id, id => hits[id].Distinct().Order().ToArray());

        void AddHits(string id, int[] prismIndices)
        {
            if (!hits.TryGetValue(id, out var hitIndices))
                hits[id] = hitIndices = [];
            hitIndices.AddRange(prismIndices);
        }
    }

    // Records the prisms of each that intersect a prism of the other.
    private void CheckPair(PlacedCollider collider, PlacedCollider other)
    {
        if (!collider.BoundingCircle.Intersects(other.BoundingCircle))
            return;

        var hits = new bool[collider.Tree.Prisms.Length];
        var otherHits = new bool[other.Tree.Prisms.Length];
        collider.Tree.FindIntersections(
            collider.Pose,
            other.Tree,
            other.Pose,
            hits,
            otherHits);
        if (hits.Contains(true))
            _pairHits[(collider.Id, other.Id)]
                = (ToIndices(hits), ToIndices(otherHits));

        static int[] ToIndices(bool[] marks)
            => [.. marks
                .Index()
                .Where(mark => mark.Item)
                .Select(mark => mark.Index)];
    }
}
using Zimo.Assets;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Visualization;

namespace Zimo.UI.Collisions;

using ModelCollider = (CompoundShape Collider, Point2d Center);
using PlacedCollider = (
    string Id,
    CompoundShape Collider,
    Pose2d Pose,
    Circle2d BoundingCircle);
using PairHits = (HashSet<int> PrismIndices, HashSet<int> OtherPrismIndices);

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
    private readonly Dictionary<string, ModelCollider> _models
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
    /// Sets the collider of the model at <paramref name="url"/>, in the model's
    /// frame, and the point of that frame drawn at its box's center.
    /// </summary>
    public void SetCollider(string url, CompoundShape collider, Point2d center)
    {
        _models[url] = (collider, center);
        Version++;
    }

    /// <summary>
    /// Finds, by the id of each object in <paramref name="scene"/> that draws
    /// prisms, the indices of those that intersect another object's.
    /// </summary>
    public Dictionary<string, int[]> FindCollisions(Scene scene)
    {
        Dictionary<string, PlacedCollider> colliders = new(StringComparer.Ordinal);
        foreach (var primitive in scene.Boxes)
        {
            var (id, box, style) = (primitive.Id, primitive.Box, primitive.Style);
            // A model on a flat box is not drawn.
            if (style is not { Model: { } url, Display: ModelDisplayMode.Prisms }
                || box.HalfLength == 0
                || box.HalfWidth == 0
                || !_models.TryGetValue(url.OriginalString, out var model))
                continue;

            // The model's center sits on the box's.
            var modelOrigin = box.Pose.TransformPoint(
                new(-model.Center.X, -model.Center.Y));
            var pose = box.Pose with { X = modelOrigin.X, Y = modelOrigin.Y };
            var boundingCircle = model.Collider.BoundingCircle with
            {
                Center = pose.TransformPoint(model.Collider.BoundingCircle.Center)
            };
            colliders[id] = (id, model.Collider, pose, boundingCircle);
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
            foreach (var otherCollider in colliders.Values)
                if (otherCollider.Id != id
                    && !(changedIds.Contains(otherCollider.Id)
                        && string.CompareOrdinal(otherCollider.Id, id) < 0))
                    CheckPair(collider, otherCollider);
        }
        _lastColliders = colliders;

        Dictionary<string, HashSet<int>> hitIndicesById
            = new(StringComparer.Ordinal);
        foreach (var ((id, otherId), (prismIndices, otherPrismIndices)) in _pairHits)
        {
            AddHits(id, prismIndices);
            AddHits(otherId, otherPrismIndices);
        }
        // In scene order, so an unchanged result serializes the same.
        return colliders.Keys
            .Where(hitIndicesById.ContainsKey)
            .ToDictionary(
                id => id,
                id => hitIndicesById[id].Order().ToArray());

        void AddHits(string id, HashSet<int> prismIndices)
        {
            if (!hitIndicesById.TryGetValue(id, out var hitIndices))
                hitIndicesById[id] = hitIndices = [];
            hitIndices.UnionWith(prismIndices);
        }

        // Records the prisms of each that intersect a prism of the other.
        void CheckPair(PlacedCollider collider, PlacedCollider otherCollider)
        {
            if (!collider.BoundingCircle.Intersects(otherCollider.BoundingCircle))
                return;

            HashSet<int> hitPrismIndices = [];
            HashSet<int> otherHitPrismIndices = [];
            collider.Collider.FindIntersections(
                collider.Pose,
                otherCollider.Collider,
                otherCollider.Pose,
                hitPrismIndices,
                otherHitPrismIndices);
            if (hitPrismIndices.Count > 0)
                _pairHits[(collider.Id, otherCollider.Id)]
                    = (hitPrismIndices, otherHitPrismIndices);
        }
    }
}
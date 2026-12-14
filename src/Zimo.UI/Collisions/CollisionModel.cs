using System.Collections.Immutable;
using System.Runtime.InteropServices;
using Zimo.Assets;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Visualization;

namespace Zimo.UI.Collisions;

using ModelColliders = (
    ImmutableArray<PrismCollider> Prisms,
    Point2d Center,
    Circle2d BoundingCircle);
using PlacedCollider = (
    string Id,
    ImmutableArray<PrismCollider> Prisms,
    Pose2d Pose,
    Circle2d BoundingCircle,
    bool[] Hits);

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

    /// <summary>Incremented when a model's collider is set.</summary>
    public long Version { get; private set; }

    /// <summary>
    /// Sets the collider of the model at <paramref name="url"/>, its prisms in
    /// the model's frame, and the point of that frame drawn at its box's
    /// center.
    /// </summary>
    public void SetCollider(
        string url,
        ImmutableArray<PrismCollider> prisms,
        Point2d center)
    {
        Point2d[] vertices
            = [.. prisms.SelectMany(prism => prism.Prism.Footprint.Vertices)];
        _models[url] = (prisms, center, Circle2d.CreateMinEnclosing(vertices));
        Version++;
    }

    /// <summary>
    /// Finds, by the id of each object in <paramref name="scene"/> that draws
    /// prisms, the indices of those that intersect another object's.
    /// </summary>
    public Dictionary<string, int[]> FindCollisions(Scene scene)
    {
        List<PlacedCollider> colliders = [];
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
            var boundingCircle = model.BoundingCircle with
            {
                Center = pose.TransformPoint(model.BoundingCircle.Center)
            };
            colliders.Add((id, model.Prisms, pose, boundingCircle,
                new bool[model.Prisms.Length]));
        }

        var placed = CollectionsMarshal.AsSpan(colliders);
        for (var index = 0; index < placed.Length; index++)
            foreach (var other in placed[(index + 1)..])
                MarkHits(placed[index], other);

        return colliders
            .Where(collider => collider.Hits.Contains(true))
            .ToDictionary(
                collider => collider.Id,
                collider => collider.Hits
                    .Index()
                    .Where(hit => hit.Item)
                    .Select(hit => hit.Index)
                    .ToArray());
    }

    // Marks the prisms of each that intersect a prism of the other.
    private static void MarkHits(PlacedCollider collider, PlacedCollider other)
    {
        if (!collider.BoundingCircle.Intersects(other.BoundingCircle))
            return;

        for (var index = 0; index < collider.Prisms.Length; index++)
            for (var otherIndex = 0; otherIndex < other.Prisms.Length; otherIndex++)
                if (collider.Prisms[index].Intersects(
                        collider.Pose, other.Prisms[otherIndex], other.Pose))
                {
                    collider.Hits[index] = true;
                    other.Hits[otherIndex] = true;
                }
    }
}
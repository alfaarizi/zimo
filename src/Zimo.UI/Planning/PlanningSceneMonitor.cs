using Zimo.Core.Numerics;
using Zimo.Planning;
using Zimo.Planning.CollisionDetection;
using Zimo.Visualization;

namespace Zimo.UI.Planning;

/// <summary>Keeps a planning scene as the editor's scene is.</summary>
/// <remarks>Based on MoveIt's PlanningSceneMonitor.</remarks>
internal sealed class PlanningSceneMonitor
{
    private readonly PlanningScene _planningScene = new();

    private readonly Dictionary<
        string,
        (CompoundShape Collider, Point2d BoundsCenter)> _modelsByUrl
        = new(StringComparer.Ordinal);

    /// <summary>Incremented when a model is set.</summary>
    public long Version { get; private set; }

    /// <summary>
    /// Sets the collider of the model at <paramref name="url"/>, in the model's
    /// frame, and the point of that frame drawn at its box's center.
    /// </summary>
    public void SetModel(string url, CompoundShape collider, Point2d boundsCenter)
    {
        _modelsByUrl[url] = (collider, boundsCenter);
        Version++;
    }

    /// <summary>
    /// Replaces the planning scene with what collides in
    /// <paramref name="scene"/>. A scene rule.
    /// </summary>
    public void Update(Scene scene)
    {
        List<CollisionObject> collisionObjects = [];
        foreach (var box in scene.Boxes)
            // Only prisms collide, since only they have heights, and a model on
            // a flat box is not drawn.
            if (box.Style is { Model: { } url, Display: ModelDisplayMode.Prisms }
                && box.Box is { HalfLength: > 0, HalfWidth: > 0 }
                && _modelsByUrl.TryGetValue(url.OriginalString, out var model))
                collisionObjects.Add(new(
                    box.Id,
                    model.Collider,
                    box.GetModelPose(model.BoundsCenter)));
        _planningScene.Update(collisionObjects);
    }

    /// <summary>
    /// Finds, by the id of each object that draws prisms, the indices of those
    /// that intersect another object's.
    /// </summary>
    public IReadOnlyDictionary<string, int[]> CheckCollision()
        => _planningScene.CheckCollision().CollidingPrismIndicesById;
}
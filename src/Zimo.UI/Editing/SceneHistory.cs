using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Editing;

/// <summary>
/// Undo and redo for a scene, by snapshots of its boxes.
/// </summary>
public sealed class SceneHistory(Scene scene)
{
    private const int Capacity = 100;

    private readonly List<BoxPrimitive[]> _undo = [];
    private readonly List<BoxPrimitive[]> _redo = [];
    private object? _mergeKey;

    public bool CanUndo
        => _undo.Count > 0;

    public bool CanRedo
        => _redo.Count > 0;

    /// <summary>
    /// Makes <paramref name="change"/> a step to undo, merged into the step
    /// before if both have the same <paramref name="mergeKey"/>, unless it
    /// changes nothing.
    /// </summary>
    public void Record(Action change, object? mergeKey = null)
    {
        if (mergeKey is not null && mergeKey.Equals(_mergeKey))
        {
            change();
            return;
        }

        BoxPrimitive[] before = [.. scene.Boxes];
        change();
        if (scene.Boxes.SequenceEqual(before))
            return;

        if (_undo.Count == Capacity)
            _undo.RemoveAt(0);
        _undo.Add(before);
        _redo.Clear();
        _mergeKey = mergeKey;
    }

    public void Undo()
        => Step(_undo, _redo);

    public void Redo()
        => Step(_redo, _undo);

    // Restores the last snapshot of from, saving the scene's in to.
    private void Step(List<BoxPrimitive[]> from, List<BoxPrimitive[]> to)
    {
        if (from.Count == 0)
            return;

        to.Add([.. scene.Boxes]);
        scene.ReplaceBoxes(from[^1]);
        from.RemoveAt(from.Count - 1);
        _mergeKey = null;
    }
}
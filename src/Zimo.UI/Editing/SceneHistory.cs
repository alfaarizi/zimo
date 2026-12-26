using System.Collections.Immutable;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Editing;

/// <summary>
/// Undo and redo for a scene, by snapshots of its boxes.
/// </summary>
public sealed class SceneHistory(Scene scene)
{
    private const int MaxUndoStepCount = 100;

    private readonly List<ImmutableArray<BoxPrimitive>> _undoSnapshots = [];
    private readonly List<ImmutableArray<BoxPrimitive>> _redoSnapshots = [];
    private object? _mergeKey;

    public bool CanUndo
        => _undoSnapshots.Count > 0;

    public bool CanRedo
        => _redoSnapshots.Count > 0;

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

        var before = scene.Boxes;
        change();
        if (scene.Boxes.SequenceEqual(before))
            return;

        if (_undoSnapshots.Count == MaxUndoStepCount)
            _undoSnapshots.RemoveAt(0);
        _undoSnapshots.Add(before);
        _redoSnapshots.Clear();
        _mergeKey = mergeKey;
    }

    public void Undo()
        => Step(_undoSnapshots, _redoSnapshots);

    public void Redo()
        => Step(_redoSnapshots, _undoSnapshots);

    // Restores the last of restoredSnapshots, saving the scene's to
    // savedSnapshots.
    private void Step(
        List<ImmutableArray<BoxPrimitive>> restoredSnapshots,
        List<ImmutableArray<BoxPrimitive>> savedSnapshots)
    {
        if (restoredSnapshots.Count == 0)
            return;

        savedSnapshots.Add(scene.Boxes);
        scene.ReplaceBoxes(restoredSnapshots[^1].AsSpan());
        restoredSnapshots.RemoveAt(restoredSnapshots.Count - 1);
        _mergeKey = null;
    }
}
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Visualization.Primitives;

namespace Zimo.Visualization;

public sealed class Scene
{
    private OrderedDictionary<string, BoxPrimitive> _boxes
        = new(StringComparer.Ordinal);
    private readonly List<Action<Scene>> _rules = [];
    private bool _isApplyingRules;

    /// <summary>The style of boxes set without one.</summary>
    public static VisualStyle DefaultStyle { get; } = new(0x527da5);

    public IReadOnlyList<BoxPrimitive> Boxes
        => _boxes.Values;

    /// <summary>Incremented by every change.</summary>
    public long Version { get; private set; }

    /// <summary>
    /// Incremented when a box is added, removed or reordered.
    /// </summary>
    public long MembershipVersion { get; private set; }

    public BoxPrimitive this[string id]
        => _boxes[id];

    public bool Contains(string id)
        => _boxes.ContainsKey(id);

    public bool TryGetBox(string id, out BoxPrimitive box)
        => _boxes.TryGetValue(id, out box);

    public void SetBox(string id, Obb2d box, VisualStyle? style = null)
    {
        ArgumentException.ThrowIfNullOrEmpty(id);
        SetBoxes(new BoxPrimitive(id, box, style ?? DefaultStyle));
    }

    public void SetBox(string id, Aabb2d box, VisualStyle? style = null)
    {
        var halfWidth = (box.Max.X - box.Min.X) * 0.5;
        var halfLength = (box.Max.Y - box.Min.Y) * 0.5;
        SetBox(
            id,
            new Obb2d(
                new(box.Min.X + halfWidth, box.Min.Y + halfLength, 0),
                halfLength,
                halfWidth),
            style);
    }

    /// <summary>Sets the boxes, then applies the rules once.</summary>
    public void SetBoxes(params ReadOnlySpan<BoxPrimitive> boxes)
    {
        foreach (var box in boxes)
            ArgumentException.ThrowIfNullOrEmpty(box.Id, nameof(boxes));

        var version = Version;
        foreach (var box in boxes)
            Set(box);
        if (Version != version)
            ApplyRules();
    }

    /// <summary>
    /// Replaces the boxes with these, in order, then applies the rules once.
    /// </summary>
    public void ReplaceBoxes(ReadOnlySpan<BoxPrimitive> boxes)
    {
        var replacement = new OrderedDictionary<string, BoxPrimitive>(
            boxes.Length, StringComparer.Ordinal);
        foreach (var box in boxes)
        {
            ArgumentException.ThrowIfNullOrEmpty(box.Id, nameof(boxes));
            replacement.Add(box.Id, box);
        }

        var sameIds = _boxes.Keys.SequenceEqual(replacement.Keys);
        if (sameIds && _boxes.Values.SequenceEqual(replacement.Values))
            return;

        _boxes = replacement;
        if (!sameIds)
            MembershipVersion++;
        Version++;
        ApplyRules();
    }

    public void SetPose(string id, Pose2d pose)
    {
        var primitive = _boxes[id];
        var box = primitive.Box;
        SetBoxes(
            primitive with { Box = new(pose, box.HalfLength, box.HalfWidth) });
    }

    public void SetStyle(string id, VisualStyle style)
        => SetBoxes(_boxes[id] with { Style = style });

    /// <summary>
    /// Adds a rule, to apply now and after every change but those of rules,
    /// in the order added.
    /// </summary>
    public void AddRule(Action<Scene> rule)
    {
        ArgumentNullException.ThrowIfNull(rule);
        _rules.Add(rule);
        ApplyRules();
    }

    public bool Remove(string id)
    {
        if (!_boxes.Remove(id))
            return false;
        MembershipVersion++;
        Version++;
        ApplyRules();
        return true;
    }

    /// <summary>Removes every box and rule.</summary>
    public void Clear()
    {
        _rules.Clear();
        if (_boxes.Count == 0)
            return;
        _boxes.Clear();
        MembershipVersion++;
        Version++;
    }

    private void Set(BoxPrimitive primitive)
    {
        if (_boxes.TryAdd(primitive.Id, primitive, out var index))
            MembershipVersion++;
        else if (_boxes.GetAt(index).Value == primitive)
            return;
        else
            _boxes.SetAt(index, primitive);
        Version++;
    }

    private void ApplyRules()
    {
        if (_isApplyingRules)
            return;

        _isApplyingRules = true;
        try
        {
            foreach (var rule in _rules)
                rule(this);
        }
        finally
        {
            _isApplyingRules = false;
        }
    }
}
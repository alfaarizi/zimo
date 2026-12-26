using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using Zimo.Visualization.Primitives;

namespace Zimo.Visualization;

public sealed class Scene
{
    private OrderedDictionary<string, BoxPrimitive> _boxesById
        = new(StringComparer.Ordinal);
    private ImmutableArray<BoxPrimitive> _boxes;
    private readonly List<Action<Scene>> _rules = [];
    private bool _isApplyingRules;

    /// <summary>The style of boxes set without one.</summary>
    public static VisualStyle DefaultStyle { get; } = new(0x527da5);

    /// <summary>
    /// The boxes in order, as a snapshot that later changes don't alter.
    /// </summary>
    public ImmutableArray<BoxPrimitive> Boxes
        => _boxes.IsDefault ? _boxes = [.. _boxesById.Values] : _boxes;

    /// <summary>Incremented by every change.</summary>
    public long Version
    {
        get;
        private set
        {
            field = value;
            _boxes = default;
        }
    }

    /// <summary>
    /// Incremented when a box is added, removed or reordered.
    /// </summary>
    public long MembershipVersion { get; private set; }

    public BoxPrimitive this[string id]
        => _boxesById[id];

    public bool Contains(string id)
        => _boxesById.ContainsKey(id);

    public bool TryGetBox(string id, [MaybeNullWhen(false)] out BoxPrimitive box)
        => _boxesById.TryGetValue(id, out box);

    public void SetBox(string id, Obb2d box, VisualStyle? style = null)
    {
        ArgumentException.ThrowIfNullOrEmpty(id);
        SetBoxes(new BoxPrimitive(id, box, style ?? DefaultStyle));
    }

    public void SetBox(string id, Aabb2d box, VisualStyle? style = null)
    {
        var halfExtent = 0.5 * (box.Max - box.Min);
        var (x, y) = box.Min + halfExtent;
        SetBox(id, new Obb2d(new(x, y, 0), halfExtent.X, halfExtent.Y), style);
    }

    /// <summary>Sets the boxes, then applies the rules once.</summary>
    public void SetBoxes(params ReadOnlySpan<BoxPrimitive> boxes)
    {
        foreach (var box in boxes)
            ArgumentException.ThrowIfNullOrEmpty(box.Id, nameof(boxes));

        var versionBefore = Version;
        foreach (var box in boxes)
            Set(box);
        if (Version != versionBefore)
            ApplyRules();

        void Set(BoxPrimitive primitive)
        {
            if (_boxesById.TryAdd(primitive.Id, primitive, out var boxIndex))
                MembershipVersion++;
            else if (_boxesById.GetAt(boxIndex).Value == primitive)
                return;
            else
                _boxesById.SetAt(boxIndex, primitive);
            Version++;
        }
    }

    /// <summary>
    /// Replaces the boxes with these, in order, then applies the rules once.
    /// </summary>
    public void ReplaceBoxes(ReadOnlySpan<BoxPrimitive> boxes)
    {
        var boxesById = new OrderedDictionary<string, BoxPrimitive>(
            boxes.Length, StringComparer.Ordinal);
        foreach (var box in boxes)
        {
            ArgumentException.ThrowIfNullOrEmpty(box.Id, nameof(boxes));
            boxesById.Add(box.Id, box);
        }

        var hasSameIds = _boxesById.Keys.SequenceEqual(boxesById.Keys);
        if (hasSameIds && _boxesById.Values.SequenceEqual(boxesById.Values))
            return;

        _boxesById = boxesById;
        if (!hasSameIds)
            MembershipVersion++;
        Version++;
        ApplyRules();
    }

    public void SetStyle(string id, VisualStyle style)
        => SetBoxes(_boxesById[id] with { Style = style });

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
        if (!_boxesById.Remove(id))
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
        if (_boxesById.Count == 0)
            return;
        _boxesById.Clear();
        MembershipVersion++;
        Version++;
    }

    /// <summary>
    /// Applies the rules, as after a change, for rules that read more than the
    /// scene.
    /// </summary>
    public void ApplyRules()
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
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Visualization.Primitives;

namespace Zimo.Visualization;

public sealed class Scene
{
    private static readonly VisualStyle DefaultStyle = new(0x527da5);

    private readonly OrderedDictionary<string, BoxPrimitive> _boxes
        = new(StringComparer.Ordinal);

    public IReadOnlyList<BoxPrimitive> Boxes
        => _boxes.Values;

    /// <summary>Incremented by every change.</summary>
    public long Version { get; private set; }

    /// <summary>Incremented when a box is added or removed.</summary>
    public long MembershipVersion { get; private set; }

    public BoxPrimitive this[string id]
        => _boxes[id];

    public bool Contains(string id)
        => _boxes.ContainsKey(id);

    public void SetBox(string id, Obb2d box, VisualStyle? style = null)
    {
        ArgumentException.ThrowIfNullOrEmpty(id);
        Set(new(id, box, style ?? DefaultStyle));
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

    public void SetPose(string id, Pose2d pose)
    {
        var primitive = _boxes[id];
        var box = primitive.Box;
        Set(primitive with { Box = new(pose, box.HalfLength, box.HalfWidth) });
    }

    public void SetStyle(string id, VisualStyle style)
        => Set(_boxes[id] with { Style = style });

    public bool Remove(string id)
    {
        if (!_boxes.Remove(id))
            return false;
        MembershipVersion++;
        Version++;
        return true;
    }

    public void Clear()
    {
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
}
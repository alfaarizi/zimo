using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Visualization.Primitives;

namespace Zimo.Visualization;

public sealed class Scene
{
    private readonly OrderedDictionary<string, BoxVisual> _boxes 
        = new(StringComparer.Ordinal);

    public IReadOnlyList<BoxVisual> Boxes 
        => _boxes.Values;

    public void SetBox(string id, Obb2d box, VisualStyle? style = null)
        => _boxes[id] = new(id, box, style ?? new VisualStyle(0x527da5));

    public void SetBox(string id, Aabb2d box, VisualStyle? style = null)
    {
        var halfLength = (box.Max.X - box.Min.X) * 0.5;
        var halfWidth = (box.Max.Y - box.Min.Y) * 0.5;
        SetBox(
            id,
            new Obb2d(
                new(box.Min.X + halfLength, box.Min.Y + halfWidth, 0),
                halfLength,
                halfWidth),
            style);
    }

    public void SetPose(string id, Pose2d pose)
    {
        var visual = _boxes[id];
        _boxes[id] = visual with
        {
            Box = new(pose, visual.Box.HalfLength, visual.Box.HalfWidth)
        };
    }

    public void SetStyle(string id, VisualStyle style)
        => _boxes[id] = _boxes[id] with { Style = style };

    public bool Remove(string id) 
        => _boxes.Remove(id);

    public void Clear()
        => _boxes.Clear();
}
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Visualization.Primitives;

namespace Zimo.Visualization;

public sealed class VisualizationScene
{
    private const double DefaultHeight = 0.25;

    private readonly Dictionary<string, BoxVisual> _boxes = new(StringComparer.Ordinal);

    public IReadOnlyCollection<BoxVisual> Boxes => _boxes.Values;

    public void SetBox(
        string id,
        Obb2d box,
        VisualStyle? style = null,
        double height = DefaultHeight)
    {
        if (!double.IsFinite(height) || height <= 0)
            throw new ArgumentOutOfRangeException(nameof(height));
        _boxes[id] = new(
            id,
            box,
            height,
            style ?? new VisualStyle(0x527da5));
    }

    public void SetBox(
        string id,
        Aabb2d box,
        VisualStyle? style = null,
        double height = DefaultHeight)
    {
        var halfLength = (box.Max.X - box.Min.X) * 0.5;
        var halfWidth = (box.Max.Y - box.Min.Y) * 0.5;
        SetBox(
            id,
            new Obb2d(
                new(box.Min.X + halfLength, box.Min.Y + halfWidth, 0),
                halfLength,
                halfWidth),
            style ?? new VisualStyle(0xaeb6bf, VisualDrawMode.Outline),
            height);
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

    public bool Remove(string id) => _boxes.Remove(id);

    public void Clear() => _boxes.Clear();
}
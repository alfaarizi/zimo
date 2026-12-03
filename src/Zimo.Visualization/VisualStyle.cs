namespace Zimo.Visualization;

public readonly record struct VisualStyle(
    uint Color,
    FillMode FillMode = FillMode.Wireframe,
    int ZIndex = 0);
namespace Zimo.Visualization;

public readonly record struct VisualStyle(
    uint Color,
    VisualDrawMode DrawMode = VisualDrawMode.Solid);
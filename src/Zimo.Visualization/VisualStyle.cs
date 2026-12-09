namespace Zimo.Visualization;

/// <summary>
/// How a box is drawn: its color and fill, its order among the others, and
/// the glTF or STL model, if any, drawn as large as fits in it.
/// </summary>
public readonly record struct VisualStyle(
    uint Color,
    FillMode FillMode = FillMode.Wireframe,
    int ZIndex = 0,
    Uri? Model = null);
namespace Zimo.Visualization;

/// <summary>
/// How a box is drawn, its color and fill, its order among the others, and
/// the glTF or STL model, if any, drawn in its place as it is, its footprint
/// centered on the box, as its mesh or a part of its collider.
/// </summary>
public readonly record struct VisualStyle(
    uint Color,
    FillMode FillMode = FillMode.Wireframe,
    int ZIndex = 0,
    Uri? Model = null,
    ModelDisplayMode Display = ModelDisplayMode.Mesh);
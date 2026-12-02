using Zimo.Core.Geometry;

namespace Zimo.Visualization.Primitives;

public readonly record struct BoxVisual(
    string Id,
    Obb2d Box,
    double Height,
    VisualStyle Style);
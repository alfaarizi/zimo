using Zimo.Core.Geometry;

namespace Zimo.Visualization.Primitives;

public readonly record struct BoxPrimitive(
    string Id,
    Obb2d Box,
    VisualStyle Style);
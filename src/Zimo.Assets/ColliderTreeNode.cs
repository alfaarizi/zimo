using Zimo.Core.Geometry;

namespace Zimo.Assets;

/// <summary>
/// Represents a node of a <see cref="ColliderTree"/> with a bounding circle
/// and height range.
/// </summary>
public readonly record struct ColliderTreeNode(
    Circle2d Circle,
    double BottomHeight,
    double TopHeight);
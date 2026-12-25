using System.Collections.Immutable;
using Zimo.Core.Geometry;

namespace Zimo.UI.Collisions;

/// <summary>
/// Represents the convex prisms and bounding cylinders displayed for a collider.
/// </summary>
public sealed record ColliderShapes(
    ImmutableArray<ConvexPrism3d> Prisms,
    ImmutableArray<Cylinder3d> BoundingCylinders);
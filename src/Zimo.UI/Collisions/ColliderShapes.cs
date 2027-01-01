using System.Collections.Immutable;
using Zimo.Core.Geometry;

namespace Zimo.UI.Collisions;

/// <summary>
/// Represents the convex prisms and bounding boxes displayed for a collider.
/// </summary>
internal sealed record ColliderShapes(
    ImmutableArray<ConvexPrism3d> Prisms,
    ImmutableArray<Aabb3d> BoundingBoxes);
using System.Collections.Immutable;
using Zimo.Assets;
using Zimo.Core.Geometry;

namespace Zimo.UI.Collisions;

/// <summary>
/// Represents what the viewport draws of a collider, its prisms, its bounding
/// cylinders and its landing gear, if any.
/// </summary>
/// <remarks>
/// The landing gear counts as part of the collider, as Unity's wheel colliders
/// do.
/// </remarks>
public sealed record ColliderShapes(
    ImmutableArray<ConvexPrism3d> Prisms,
    ImmutableArray<Cylinder3d> BoundingCylinders,
    LandingGear? LandingGear);
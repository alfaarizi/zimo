using System.Collections.Immutable;
using Zimo.Assets;
using Zimo.Core.Geometry;

namespace Zimo.UI.Collisions;

/// <summary>
/// Represents what the viewport draws of a collider, its prisms and the
/// circles of its tree.
/// </summary>
public sealed record ColliderShapes(
    ImmutableArray<ConvexPrism> Prisms,
    ColliderTreeNode[] Nodes);
using System.Collections.Immutable;
using Zimo.Core.Geometry;

namespace Zimo.Assets;

/// <summary>
/// Represents the prisms of a guillotine decomposition and its cuts, in the order
/// made. This class cannot be inherited.
/// </summary>
public sealed record GuillotineDecomposition(
    ImmutableArray<ConvexPrism> Prisms,
    ImmutableArray<GuillotineCut> Cuts);
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.UI.Towing;

/// <summary>Represents a tug of the vehicle library.</summary>
/// <param name="Info">The tug's geometry and kinematic limits.</param>
/// <param name="TowbarLength">
/// The length of the towbar it tows with, in meters, or
/// <see langword="null"/> for towbarless towing.
/// </param>
/// <param name="ModelCenter">
/// Its model's footprint center in its frame, in meters, the model's +X along
/// its own.
/// </param>
internal sealed record Tug(
    TugInfo Info,
    double? TowbarLength,
    Point2d ModelCenter);
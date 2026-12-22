using Zimo.Planning.Vehicles;

namespace Zimo.UI.Towing;

/// <summary>Represents a tug that a landing gear part can couple.</summary>
/// <param name="Tug">The tug's geometry and kinematic limits.</param>
/// <param name="TowbarLength">
/// The towbar length, in meters, or <see langword="null"/> for towbarless
/// towing.
/// </param>
/// <param name="Model">The model drawn for the tug.</param>
internal sealed record TugPreset(
    TugInfo Tug,
    double? TowbarLength,
    TugModel Model);
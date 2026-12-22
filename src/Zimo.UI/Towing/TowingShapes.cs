using Zimo.Core.Numerics;

namespace Zimo.UI.Towing;

/// <summary>
/// Represents what a landing gear part's wedge draws of the tug that it
/// couples, in the model's frame.
/// </summary>
/// <param name="TowingAngle">The towing angle, in degrees.</param>
/// <param name="IsTowingAngleExceeded">
/// Whether the towing angle exceeds the landing gear's max towing angle.
/// </param>
/// <param name="Hitch">
/// The tug's end of the towbar, or <see langword="null"/> for towbarless
/// towing.
/// </param>
/// <param name="IsTowbarAngleExceeded">
/// Whether the towbar angle exceeds the tug's max towbar angle.
/// </param>
public sealed record TowingShapes(
    double TowingAngle,
    bool IsTowingAngleExceeded,
    Point2d? Hitch,
    bool IsTowbarAngleExceeded);
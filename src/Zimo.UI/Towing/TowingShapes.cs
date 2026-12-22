namespace Zimo.UI.Towing;

/// <summary>
/// Represents what a landing gear part's wedge draws of the tug coupled to it.
/// </summary>
/// <param name="TowingAngle">The towing angle, in degrees.</param>
/// <param name="IsTowingAngleExceeded">
/// Whether the towing angle exceeds the landing gear's max towing angle.
/// </param>
public sealed record TowingShapes(
    double TowingAngle,
    bool IsTowingAngleExceeded);
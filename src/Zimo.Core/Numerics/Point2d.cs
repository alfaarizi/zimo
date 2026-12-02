namespace Zimo.Core.Numerics;

/// <summary>
/// Represents a point in 2D space.
/// </summary>
/// <param name="X">The x-coordinate of the point.</param>
/// <param name="Y">The y-coordinate of the point.</param>
public readonly record struct Point2d(double X, double Y);
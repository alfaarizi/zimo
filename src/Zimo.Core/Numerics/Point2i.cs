namespace Zimo.Core.Numerics;

/// <summary>Represents a 2D point with integer coordinates.</summary>
/// <remarks>Based on OpenCV's Point2i.</remarks>
public readonly record struct Point2i(int X, int Y);
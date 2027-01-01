namespace Zimo.Core.Numerics;

/// <summary>Represents a 2D point with integer coordinates.</summary>
public readonly record struct Point2i(int X, int Y)
{
    /// <summary>Converts the point to floating-point coordinates.</summary>
    public Point2d ToPoint2d()
        => new(X, Y);
}
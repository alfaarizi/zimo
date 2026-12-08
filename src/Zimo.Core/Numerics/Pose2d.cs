using System.Text.Json.Serialization;

namespace Zimo.Core.Numerics;

/// <summary>
/// Represents a pose in 2D space.
/// </summary>
public readonly record struct Pose2d
{

    public double X { get; init; }
    public double Y { get; init; }
    public double Theta { get; }
    
    public double SinTheta { get; }
    public double CosTheta => Theta == 0d ? 1d : field;

    /// <summary>
    /// Gets the identity pose (0, 0, 0).
    /// </summary>
    public static Pose2d Identity => default;

    [JsonConstructor]
    public Pose2d(double x, double y, double theta)
    {
        X = x;
        Y = y;
        Theta = theta;
        (SinTheta, CosTheta) = theta == 0d
            ? default
            : Math.SinCos(theta);
    }

    /// <summary>
    /// Transforms a point from local coordinates to world coordinates using this pose.
    /// </summary>
    /// <param name="point">The point in local coordinates.</param>
    /// <returns>The point in world coordinates.</returns>
    public Point2d TransformPoint(Point2d point)
    {
        return new(
            X + CosTheta * point.X + SinTheta * point.Y,
            Y - SinTheta * point.X + CosTheta * point.Y);
    }

    /// <summary>
    /// Transforms a point from world coordinates to local coordinates using this pose.
    /// </summary>
    /// <param name="point">The point in world coordinates.</param>
    /// <returns>The point in local coordinates.</returns>
    public Point2d TransformPointInverse(Point2d point)
    {
        var dx = point.X - X;
        var dy = point.Y - Y;
        return new(
            CosTheta * dx - SinTheta * dy,
            SinTheta * dx + CosTheta * dy);
    }
}
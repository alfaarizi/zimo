using System.Runtime.CompilerServices;
using System.Text.Json.Serialization;

namespace Zimo.Core.Numerics;

/// <summary>Represents a pose in 2D space.</summary>
/// <remarks>
/// Theta is measured in radians, positive counterclockwise seen from +Z, from
/// +X toward +Y.
/// </remarks>
public readonly record struct Pose2d
{
    public double X { get; init; }
    public double Y { get; init; }
    public double Theta { get; }

    public double SinTheta { get; }
    // Ensures the default pose has an identity rotation.
    public double CosTheta => Theta == 0d ? 1d : field;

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

    // Reuses the composed rotation without calling Math.SinCos.
    // Based on Box2D's b2InvMulRot.
    private Pose2d(
        double x,
        double y,
        double theta,
        double sinTheta,
        double cosTheta)
    {
        X = x;
        Y = y;
        Theta = theta;
        SinTheta = sinTheta;
        CosTheta = cosTheta;
    }

    /// <summary>Normalizes an angle to [-pi, pi], in radians.</summary>
    /// <remarks>Named after ROS's angles::normalize_angle.</remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static double NormalizeAngle(double angle)
        => Math.Abs(angle) <= Math.PI
            ? angle
            : Math.IEEERemainder(angle, Math.Tau);

    /// <summary>Transforms a point from local to world coordinates.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Point2d TransformPoint(Point2d point)
        => new Point2d(X, Y) + TransformDirection(point);

    /// <summary>
    /// Transforms a direction from local to world coordinates, rotating it
    /// without translating it.
    /// </summary>
    /// <remarks>Based on Unity's Transform.TransformDirection.</remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Point2d TransformDirection(Point2d direction)
        => new(
            CosTheta * direction.X - SinTheta * direction.Y,
            SinTheta * direction.X + CosTheta * direction.Y);

    /// <summary>Transforms a pose from local to world coordinates.</summary>
    /// <remarks>Based on Box2D's b2MulTransforms.</remarks>
    public Pose2d TransformPose(Pose2d pose)
    {
        var (x, y) = TransformPoint(new(pose.X, pose.Y));
        return new(
            x,
            y,
            Theta + pose.Theta,
            SinTheta * pose.CosTheta + CosTheta * pose.SinTheta,
            CosTheta * pose.CosTheta - SinTheta * pose.SinTheta);
    }

    /// <summary>Transforms a point from world to local coordinates.</summary>
    /// <remarks>Based on Unity's Transform.InverseTransformPoint.</remarks>
    public Point2d InverseTransformPoint(Point2d point)
    {
        var deltaX = point.X - X;
        var deltaY = point.Y - Y;
        return new(
            CosTheta * deltaX + SinTheta * deltaY,
            -SinTheta * deltaX + CosTheta * deltaY);
    }

    /// <summary>Transforms a pose from world to local coordinates.</summary>
    /// <remarks>Based on Box2D's b2InvMulTransforms.</remarks>
    public Pose2d InverseTransformPose(Pose2d pose)
    {
        var (x, y) = InverseTransformPoint(new(pose.X, pose.Y));
        return new(
            x,
            y,
            pose.Theta - Theta,
            CosTheta * pose.SinTheta - SinTheta * pose.CosTheta,
            CosTheta * pose.CosTheta + SinTheta * pose.SinTheta);
    }

    /// <summary>
    /// Moves the pose along a circular arc of the specified length and turn angle.
    /// </summary>
    /// <remarks>
    /// Exact for constant curvature, with straight-line motion for zero turn
    /// and rotation in place for zero length. Based on GTSAM's Pose2::Expmap.
    /// </remarks>
    public Pose2d MoveAlongArc(double length, double turn)
    {
        // Computes the chord length along the midpoint heading.
        var halfTurn = turn / 2;
        var chord = halfTurn == 0 ? length : length * Math.Sin(halfTurn) / halfTurn;
        var (sin, cos) = Math.SinCos(Theta + halfTurn);
        return new(X + chord * cos, Y + chord * sin, Theta + turn);
    }

    /// <summary>
    /// Moves the pose with a frame from <paramref name="before"/> to
    /// <paramref name="after"/>, preserving its relative pose.
    /// </summary>
    public Pose2d MoveWith(Pose2d before, Pose2d after)
    {
        var (x, y) = after.TransformPoint(
            before.InverseTransformPoint(new(X, Y)));
        return new(x, y, Theta + (after.Theta - before.Theta));
    }
}
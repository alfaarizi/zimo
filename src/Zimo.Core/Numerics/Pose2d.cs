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

    // Uses the supplied rotation sine and cosine to avoid recomputing them.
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
    /// Tests whether the positions differ by at most
    /// <paramref name="linearTolerance"/> along each axis, and the headings by at
    /// most <paramref name="angularTolerance"/>.
    /// </summary>
    /// <remarks>
    /// Headings that differ by a full turn are equivalent. Follows Drake's
    /// <c>RigidTransform::IsNearlyEqualTo</c>.
    /// </remarks>
    public bool IsNearlyEqualTo(
        Pose2d other,
        double linearTolerance,
        double angularTolerance)
        => Math.Abs(X - other.X) <= linearTolerance
            && Math.Abs(Y - other.Y) <= linearTolerance
            && Math.Abs(NormalizeAngle(Theta - other.Theta)) <= angularTolerance;

    /// <summary>Mirrors the pose across the X-axis.</summary>
    public Pose2d Mirror()
        => new(X, -Y, -Theta, -SinTheta, CosTheta);

    /// <summary>
    /// Moves the pose along a circular arc of the specified length and turn angle.
    /// </summary>
    /// <remarks>
    /// Exact for constant curvature, with straight-line motion for zero turn
    /// and rotation in place for zero length. Based on GTSAM's Pose2::Expmap.
    /// </remarks>
    public Pose2d MoveAlongArc(double length, double turnAngle)
    {
        // Computes the chord length along the midpoint heading.
        var halfTurn = turnAngle / 2;
        var chord = halfTurn == 0 ? length : length * Math.Sin(halfTurn) / halfTurn;
        var (sin, cos) = Math.SinCos(Theta + halfTurn);
        return new(X + chord * cos, Y + chord * sin, Theta + turnAngle);
    }

    /// <summary>
    /// Advances the pose at constant speed along a curve defined by three yaw rates.
    /// </summary>
    /// <remarks>
    /// Integrates the quadratic yaw-rate profile analytically for heading and uses
    /// Simpson's rule for position.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Pose2d MoveAlongCurve(
        double duration,
        double speed,
        double startYawRate,
        double middleYawRate,
        double endYawRate)
    {
        var middleTheta = Theta
            + duration / 24 * (5 * startYawRate + 8 * middleYawRate - endYawRate);
        var endTheta = Theta
            + duration / 6 * (startYawRate + 4 * middleYawRate + endYawRate);
        var (middleSin, middleCos) = Math.SinCos(middleTheta);
        var endPose = new Pose2d(0, 0, endTheta);
        var sixthTravel = speed * (duration / 6);
        return endPose with
        {
            X = X + sixthTravel * (CosTheta + 4 * middleCos + endPose.CosTheta),
            Y = Y + sixthTravel * (SinTheta + 4 * middleSin + endPose.SinTheta)
        };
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
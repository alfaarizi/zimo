using Zimo.Core.Numerics;

namespace Zimo.Core.Tests.Numerics;

public sealed class Pose2dTests
{
    private static readonly Pose2d Frame = new(1, -2, 0.7);
    private static readonly Pose2d Pose = new(-3, 4, 2.9);

    [Fact]
    public void TransformPose_ComposedRotation_MatchesSinCosOfTheSum()
    {
        var world = Frame.TransformPose(Pose);

        var (sin, cos) = Math.SinCos(Frame.Theta + Pose.Theta);
        Assert.Equal(
            Frame.TransformPoint(new(Pose.X, Pose.Y)),
            new(world.X, world.Y));
        Assert.Equal(Frame.Theta + Pose.Theta, world.Theta);
        Assert.Equal(sin, world.SinTheta, 1e-15);
        Assert.Equal(cos, world.CosTheta, 1e-15);
    }

    [Theory]
    [InlineData(0.1, -0.1, 0.01, true)]
    [InlineData(0.3, 0, 0, false)]
    [InlineData(0, 0.3, 0, false)]
    [InlineData(0, -0.3, 0, false)]
    [InlineData(0, 0, 0.03, false)]
    [InlineData(0, 0, Math.Tau, true)]
    public void IsNearlyEqualTo_MovedPose_IsWhileWithinBothTolerances(
        double deltaX,
        double deltaY,
        double deltaTheta,
        bool expected)
        => Assert.Equal(
            expected,
            Pose.IsNearlyEqualTo(
                new(Pose.X + deltaX, Pose.Y + deltaY, Pose.Theta + deltaTheta),
                linearTolerance: 0.2,
                angularTolerance: 0.02));

    [Fact]
    public void Mirror_AnyPose_MirrorsItsPointsAcrossX()
    {
        var point = new Point2d(2, 5);

        var mirrored = Pose.Mirror();

        var expected = Pose.TransformPoint(point);
        var actual = mirrored.TransformPoint(new(point.X, -point.Y));
        Assert.Equal(-Pose.Theta, mirrored.Theta);
        Assert.Equal(expected.X, actual.X, 1e-12);
        Assert.Equal(-expected.Y, actual.Y, 1e-12);
    }

    [Theory]
    [InlineData(2, 0, 2, 0, 0)]
    [InlineData(Math.PI, Math.PI / 2, 2, 2, Math.PI / 2)]
    [InlineData(0, 1, 0, 0, 1)]
    [InlineData(2, 1e-12, 2, 1e-12, 1e-12)]
    public void MoveAlongArc_FromTheOrigin_EndsOnTheArc(
        double length,
        double turn,
        double x,
        double y,
        double theta)
    {
        // Straight, a quarter circle of radius 2, in place, and nearly straight.
        var pose = default(Pose2d).MoveAlongArc(length, turn);

        Assert.Equal(x, pose.X, 1e-12);
        Assert.Equal(y, pose.Y, 1e-12);
        Assert.Equal(theta, pose.Theta, 1e-15);
    }

    [Theory]
    [InlineData(-3, -3)]
    [InlineData(Math.PI, Math.PI)]
    [InlineData(-Math.PI, -Math.PI)]
    [InlineData(1.5 * Math.PI, -Math.PI / 2)]
    [InlineData(-1.5 * Math.PI, Math.PI / 2)]
    [InlineData(3 * Math.Tau + 1, 1)]
    public void NormalizeAngle_AnyAngle_IsWithinHalfATurn(
        double angle,
        double expected)
        => Assert.Equal(expected, Pose2d.NormalizeAngle(angle), 1e-14);

    [Fact]
    public void TransformPose_ThenInverseTransformPose_ReturnsThePose()
    {
        var local = Frame.InverseTransformPose(Frame.TransformPose(Pose));

        Assert.Equal(Pose.X, local.X, 1e-12);
        Assert.Equal(Pose.Y, local.Y, 1e-12);
        Assert.Equal(Pose.Theta, local.Theta, 1e-12);
        Assert.Equal(Pose.SinTheta, local.SinTheta, 1e-12);
        Assert.Equal(Pose.CosTheta, local.CosTheta, 1e-12);
    }
}
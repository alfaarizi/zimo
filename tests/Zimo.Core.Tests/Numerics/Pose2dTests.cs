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
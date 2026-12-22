using Zimo.Core.Numerics;

namespace Zimo.Assets.Tests;

public sealed class LandingGearTests
{
    [Fact]
    public void Pose_IsAtTheMainGearHeadingToTheTowedGear()
    {
        var landingGear = new LandingGear(new(1, 2), 7.59, new(1, -10.64), 0);

        var pose = landingGear.Pose;

        Assert.Equal(new Point2d(1, 2), new(pose.X, pose.Y));
        Assert.Equal(-Math.PI / 2, pose.Theta, 1e-15);
    }
}
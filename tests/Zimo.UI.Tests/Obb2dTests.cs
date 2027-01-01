using Zimo.Visualization;

namespace Zimo.UI.Tests;

public class Obb2dTests
{
    [Theory]
    [InlineData(0, 2, 1)]
    [InlineData(90, 1, 2)]
    [InlineData(180, 2, 1)]
    [InlineData(-45, 2.121320343559643, 2.121320343559643)]
    public void GetAabb_TurnedBox_EnclosesItAlongTheAxes(
        double degrees,
        double halfLength,
        double halfWidth)
    {
        var box = new Obb2d(new(3, -4, double.DegreesToRadians(degrees)), 2, 1);

        var bounds = box.GetAabb();

        Assert.Equal(new(3, -4, 0), bounds.Pose);
        Assert.Equal(halfLength, bounds.HalfLength, 1e-12);
        Assert.Equal(halfWidth, bounds.HalfWidth, 1e-12);
    }

    [Fact]
    public void Pose_SetToInfinity_Throws()
        => Assert.Throws<ArgumentException>(
            () => new Obb2d(default, 2, 1) with
            {
                Pose = new(double.PositiveInfinity, 0, 0)
            });
}
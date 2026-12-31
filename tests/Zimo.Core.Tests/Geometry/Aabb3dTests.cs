using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Core.Tests.Geometry;

public class Aabb3dTests
{
    // From the center to a corner of a cube with 2 m edges.
    private const double HalfDiagonal = 1.4142135623730951;

    private static readonly Aabb3d Cube = new(new(-1, -1, 0), new(1, 1, 2));

    // Turned by 45 degrees, a cube reaches a half diagonal along each axis.
    [Theory]
    [InlineData(2, 0, 0, true)]
    [InlineData(2.001, 0, 0, false)]
    [InlineData(1 + HalfDiagonal - 0.001, 0, Math.PI / 4, true)]
    [InlineData(1 + HalfDiagonal + 0.001, 0, Math.PI / 4, false)]
    // Between the corners, only the turned cube's own axes tell them apart.
    [InlineData(1.7, 1.7, Math.PI / 4, true)]
    [InlineData(1.72, 1.72, Math.PI / 4, false)]
    [InlineData(1.72, -1.72, Math.PI / 4, false)]
    public void Intersects_Cubes_OnlyWhenTheyMeet(
        double x,
        double y,
        double theta,
        bool isIntersecting)
        => Assert.Equal(isIntersecting, Cube.Intersects(Cube, new(x, y, theta)));

    [Theory]
    [InlineData(2, true)]
    [InlineData(2.001, false)]
    [InlineData(-2, true)]
    [InlineData(-2.001, false)]
    public void Intersects_CubeAbove_OnlyWhenItTouches(double z, bool isIntersecting)
    {
        var other = new Aabb3d(new(-1, -1, z), new(1, 1, z + 2));

        Assert.Equal(isIntersecting, Cube.Intersects(other, default));
    }

    [Fact]
    public void Intersects_CubesTouchingAtAnyAngle_DespiteRounding()
    {
        for (var degrees = 0; degrees < 360; degrees++)
        {
            var (sin, cos) = Math.SinCos(double.DegreesToRadians(degrees));
            var x = 1 + Math.Abs(sin) + Math.Abs(cos);

            Assert.True(
                Cube.Intersects(Cube, new(x, 0, double.DegreesToRadians(degrees))),
                $"Apart at {degrees} degrees.");
        }
    }
}
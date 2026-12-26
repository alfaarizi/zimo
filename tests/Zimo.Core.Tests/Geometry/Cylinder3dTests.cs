using Zimo.Core.Geometry;

namespace Zimo.Core.Tests.Geometry;

public class Cylinder3dTests
{
    // The prism's corners lie 0.5 m from (2, 0), from 0 to 1 m high.
    [Theory]
    [InlineData(2, 0.5, 0, 1, true)]
    [InlineData(2, 0.499, 0, 1, false)]
    [InlineData(2.1, 0.5, 0, 1, false)]
    [InlineData(2, 0.5, 0.001, 1, false)]
    [InlineData(2, 0.5, 0, 0.999, false)]
    public void Contains_Prism_NeedsAllOfItInside(
        double x,
        double radius,
        double minZ,
        double maxZ,
        bool isInside)
    {
        var prism = new ConvexPrism3d(
            new([new(1.5, 0), new(2, -0.5), new(2.5, 0), new(2, 0.5)]), 0, 1);

        var cylinder = new Cylinder3d(new(new(x, 0), radius), minZ, maxZ);

        Assert.Equal(isInside, cylinder.Contains(prism));
    }
}
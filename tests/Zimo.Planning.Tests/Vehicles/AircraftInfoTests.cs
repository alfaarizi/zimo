using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests.Vehicles;

public class AircraftInfoTests
{
    [Theory]
    [InlineData(1, true)]
    [InlineData(-1, true)]
    [InlineData(1.01, false)]
    [InlineData(Math.Tau - 0.5, true)]
    public void IsTowingAngleWithinLimits_TowingAngle_ComparesTheNormalizedAngle(
        double towingAngle,
        bool expected)
        => Assert.Equal(
            expected,
            new AircraftInfo(wheelbase: 10, maxTowingAngle: 1)
                .IsTowingAngleWithinLimits(towingAngle));

    [Fact]
    public void GetCouplingPoint_TurnedAircraft_IsTheWheelbaseAhead()
    {
        var aircraftInfo = new AircraftInfo(wheelbase: 10, maxTowingAngle: 1);

        var couplingPoint = aircraftInfo.GetCouplingPoint(
            new Pose2d(1, 2, Math.PI / 2));

        Assert.Equal(1, couplingPoint.X, 1e-12);
        Assert.Equal(12, couplingPoint.Y, 1e-12);
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(double.NaN, 1)]
    [InlineData(double.PositiveInfinity, 1)]
    [InlineData(10, 0)]
    [InlineData(10, 3.2)]
    public void Constructor_OutOfRange_Throws(
        double wheelbase,
        double maxTowingAngle)
        => Assert.Throws<ArgumentOutOfRangeException>(
            () => new AircraftInfo(wheelbase, maxTowingAngle));
}
using Zimo.Assets;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests.Vehicles;

public class ArticulatedVehicleTests
{
    [Theory]
    [InlineData("front-steer-towbarless-a320")]
    [InlineData("differential-drive-towbarless-a320")]
    [InlineData("front-steer-towbar-a320")]
    public void Constructor_PlaygroundVehicle_DoesNotThrow(string id)
        => Assert.Null(Record.Exception(
            () => Playground.Load().CreateArticulatedVehicle(id)));

    [Fact]
    public void Constructor_LandingGearWithoutWheelbase_Throws()
        => Assert.Throws<ArgumentException>(() => new ArticulatedVehicle(
            Playground.Load().Tugs["differential-drive-towbarless"],
            default(LandingGear),
            maxTowingAngle: 95));

    [Fact]
    public void Constructor_ZeroTowingAngle_Throws()
    {
        var playground = Playground.Load();

        Assert.Throws<ArgumentOutOfRangeException>(() => new ArticulatedVehicle(
            playground.Tugs["differential-drive-towbarless"],
            playground.Aircraft["a320-200"].LandingGear,
            maxTowingAngle: 0));
    }

    [Fact]
    public void Constructor_TowbarOnTowbarlessTug_Throws()
    {
        var playground = Playground.Load();
        var (landingGear, maxTowingAngle) = playground.Aircraft["a320-200"];

        Assert.Throws<ArgumentException>(() => new ArticulatedVehicle(
            playground.Tugs["front-steer-towbarless"],
            landingGear,
            maxTowingAngle,
            towbarLength: 5.2));
    }

    [Fact]
    public void Constructor_TowbarTugWithoutTowbar_Throws()
    {
        var playground = Playground.Load();
        var (landingGear, maxTowingAngle) = playground.Aircraft["a320-200"];

        Assert.Throws<ArgumentException>(() => new ArticulatedVehicle(
            playground.Tugs["front-steer-towbar"],
            landingGear,
            maxTowingAngle));
    }
}
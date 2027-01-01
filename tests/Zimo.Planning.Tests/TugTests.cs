namespace Zimo.Planning.Tests;

public class TugTests
{
    [Theory]
    [InlineData("lektro_ap8800sda_ez", null)]
    [InlineData("mototok_twin_7500_ng", null)]
    [InlineData("eagle_ett_12", "tug/towbar")]
    public void TowbarId_Package_IsNullWithoutATowbar(
        string tugName,
        string? towbarId)
        => Assert.Equal(
            towbarId,
            new Tug("tug", Playground.LoadTug(tugName), default).TowbarId);

    [Fact]
    public void GetArticulatedVehicleState_HeadingsAFullTurnApart_IsInLine()
    {
        var tug = new Tug(
            "tug", Playground.LoadTug("lektro_ap8800sda_ez"), new(0, 0, Math.Tau));
        var aircraft = new Aircraft(
            "aircraft", Playground.LoadAircraft("cessna_172"), default);

        var state = tug.GetArticulatedVehicleState(aircraft);

        Assert.Equal(0, state.TowingAngle, 1e-9);
    }
}
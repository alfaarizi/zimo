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
}
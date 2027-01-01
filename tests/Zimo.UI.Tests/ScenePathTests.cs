namespace Zimo.UI.Tests;

public class ScenePathTests
{
    [Theory]
    [InlineData("tug/towbar", "tug", true)]
    [InlineData("tug/towbar/collider", "tug", true)]
    [InlineData("tug", "", true)]
    [InlineData("tug", "tug", false)]
    [InlineData("tug2", "tug", false)]
    [InlineData("tug", "tug/towbar", false)]
    [InlineData("", "", false)]
    public void IsDescendant_Path_IsWhetherItLiesBelowTheAncestor(
        string path,
        string ancestor,
        bool expected)
        => Assert.Equal(expected, ScenePath.IsDescendant(path, ancestor));
}
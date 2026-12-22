namespace Zimo.Assets.Tests;

public sealed class SpanFieldTests
{
    private const double CellSize = 0.1;

    // How far, in cells, a cell center the surface touches may lie from it, half
    // a cell's diagonal.
    private const double SurfaceReach = 0.87;

    [Fact]
    public void Rasterize_Box_FillsTheInsideOnly()
    {
        var (positions, indices) = Meshes.CreateBox((0, 0, 0), (1, 1, 1));

        var field = SpanField.Rasterize(positions, indices, CellSize);

        AssertSolidMatches(field, 0, 1);
    }

    [Fact]
    public void Rasterize_BoxWithoutOneSide_FillsTheInside()
    {
        // The open side lets every gap reach the outside, so the winding fills.
        var (positions, indices) = Meshes.CreateBox(
            (0, 0, 0),
            (1, 1, 1),
            missingFaceIndices: [1]);

        var field = SpanField.Rasterize(positions, indices, CellSize);

        AssertSolidMatches(field, 0, 1);
    }

    [Fact]
    public void Rasterize_InwardShellInsideABox_FillsTheEnclosedCavity()
    {
        // The winding is zero in the cavity, which no gap path leaves.
        var (positions, indices) = Meshes.Join(
            Meshes.CreateBox((0, 0, 0), (1, 1, 1)),
            Meshes.CreateBox((0.3, 0.3, 0.3), (0.7, 0.7, 0.7), isInward: true));

        var field = SpanField.Rasterize(positions, indices, CellSize);

        AssertSolidMatches(field, 0, 1);
    }

    [Theory]
    [InlineData(1, 7)]
    [InlineData(1.4142135623730951, 19)]
    [InlineData(1.7320508075688772, 27)]
    public void Dilate_OneCell_AddsTheCellsWithinTheRadius(
        double radius,
        int expectedCellCount)
    {
        // A box inside one cell, so the solid is that cell.
        var (positions, indices) = Meshes.CreateBox(
            (0.02, 0.02, 0.02),
            (0.06, 0.06, 0.06));
        var field = SpanField.Rasterize(positions, indices, CellSize);

        var dilated = field.Dilate(radius);

        Assert.Equal(1, CountCells(field));
        Assert.Equal(expectedCellCount, CountCells(dilated));
    }

    internal static bool IsSolid(
        SpanField field,
        int columnIndex,
        int rowIndex,
        int layerIndex)
    {
        var spans = field.GetSpanRange(field.GetCellIndex(columnIndex, rowIndex));
        for (
            var spanIndex = spans.Start.Value;
            spanIndex < spans.End.Value;
            spanIndex++)
            if (field.BottomLayerIndices[spanIndex] <= layerIndex
                && layerIndex < field.TopLayerIndices[spanIndex])
                return true;
        return false;
    }

    // Cells whose centers are inside the cube from min to max are solid, and
    // those farther from it than the surface reaches are empty.
    private static void AssertSolidMatches(SpanField field, double min, double max)
    {
        var reach = SurfaceReach * field.CellSize;
        for (var rowIndex = 0; rowIndex < field.RowCount; rowIndex++)
            for (var columnIndex = 0; columnIndex < field.ColumnCount; columnIndex++)
                for (var layerIndex = 0; layerIndex < field.LayerCount; layerIndex++)
                {
                    double[] center =
                    [
                        field.Origin.X + (columnIndex + 0.5) * field.CellSize,
                        field.Origin.Y + (rowIndex + 0.5) * field.CellSize,
                        -(field.BottomHeight + (layerIndex + 0.5) * field.CellSize)
                    ];
                    var isSolid = IsSolid(field, columnIndex, rowIndex, layerIndex);
                    var isInside = center.All(value => value > min && value < max);
                    var distance = Math.Sqrt(center.Sum(value => Math.Pow(
                        Math.Max(Math.Max(min - value, value - max), 0),
                        2)));
                    var label = string.Join(", ", center);
                    if (isInside)
                        Assert.True(isSolid, $"({label}) is empty.");
                    else if (distance > reach)
                        Assert.False(isSolid, $"({label}) is solid.");
                }
    }

    private static int CountCells(SpanField field)
    {
        var cellCount = 0;
        for (
            var spanIndex = 0;
            spanIndex < field.BottomLayerIndices.Length;
            spanIndex++)
            cellCount += field.TopLayerIndices[spanIndex]
                - field.BottomLayerIndices[spanIndex];
        return cellCount;
    }
}
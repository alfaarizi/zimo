using Zimo.Assets.Voxels;

namespace Zimo.Assets.Tests.Voxels;

public sealed class HeightFieldTests
{
    private const double CellSize = 0.1;

    // How far, in cells, a cell center the surface touches may lie from it, half
    // a cell's diagonal.
    private const double SurfaceReach = 0.87;

    [Fact]
    public void CreateFromMesh_Box_FillsTheInsideOnly()
    {
        var (positions, indices) = Meshes.CreateBox((0, 0, 0), (1, 1, 1));

        var field = HeightField.CreateFromMesh(new(positions, indices), CellSize);

        AssertSolidMatches(field, 0, 1);
    }

    [Fact]
    public void CreateFromMesh_BoxWithoutOneSide_FillsTheInside()
    {
        // The open side lets every gap reach the outside, so the winding fills.
        var (positions, indices) = Meshes.CreateBox(
            (0, 0, 0),
            (1, 1, 1),
            missingFaceIndices: [1]);

        var field = HeightField.CreateFromMesh(new(positions, indices), CellSize);

        AssertSolidMatches(field, 0, 1);
    }

    [Fact]
    public void CreateFromMesh_InwardShellInsideABox_FillsTheEnclosedCavity()
    {
        // The winding is zero in the cavity, which no gap path leaves.
        var (positions, indices) = Meshes.Join(
            Meshes.CreateBox((0, 0, 0), (1, 1, 1)),
            Meshes.CreateBox((0.3, 0.3, 0.3), (0.7, 0.7, 0.7), isInward: true));

        var field = HeightField.CreateFromMesh(new(positions, indices), CellSize);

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
        var field = HeightField.CreateFromMesh(new(positions, indices), CellSize);

        var dilated = field.Dilate(radius);

        Assert.Equal(1, CountCells(field));
        Assert.Equal(expectedCellCount, CountCells(dilated));
    }

    internal static bool IsSolid(HeightField field, int cellX, int cellY, int cellZ)
    {
        foreach (var span in field.GetSpans(field.Grid.GetColumnIndex(cellX, cellY)))
            if (span.Contains(new(cellZ, cellZ + 1)))
                return true;
        return false;
    }

    // Cells whose centers are inside the cube from min to max are solid, and
    // those farther from it than the surface reaches are empty.
    private static void AssertSolidMatches(HeightField field, double min, double max)
    {
        var grid = field.Grid;
        var reach = SurfaceReach * grid.CellSize;
        for (var cellY = 0; cellY < grid.CellCountY; cellY++)
            for (var cellX = 0; cellX < grid.CellCountX; cellX++)
                for (var cellZ = 0; cellZ < grid.CellCountZ; cellZ++)
                {
                    var (x, y) = grid.GetColumnCenter(cellX, cellY);
                    double[] center
                        = [x, y, grid.GetCellMinZ(cellZ) + grid.CellSize / 2];
                    var isSolid = IsSolid(field, cellX, cellY, cellZ);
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

    private static int CountCells(HeightField field)
    {
        var cellCount = 0;
        for (
            var columnIndex = 0;
            columnIndex < field.Grid.ColumnCount;
            columnIndex++)
            foreach (var span in field.GetSpans(columnIndex))
                cellCount += span.CellZEnd - span.CellZStart;
        return cellCount;
    }
}
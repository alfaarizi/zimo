using Zimo.Core.Geometry;

namespace Zimo.Assets.Tests;

public sealed class PrismDecomposerTests
{
    private const double CellSize = 0.1;
    private const double Tolerance = 0.1;
    private const int BoxCount = 6;
    private const int Seed = 7;

    // Slack on point tests, in meters.
    private const double PointTolerance = 1e-9;

    [Fact]
    public void Decompose_Box_GivesOnePrism()
    {
        var (positions, indices) = Meshes.CreateBox((0, 0, 0), (1, 2, 0.5));
        var solid = SpanField.Rasterize(positions, indices, CellSize);

        var prisms = PrismDecomposer.Decompose(solid, Tolerance);

        Assert.Single(prisms);
    }

    [Fact]
    public void Decompose_RandomBoxes_CoverEverySolidCellWithinTheTolerance()
    {
        var random = new Random(Seed);
        var (positions, indices) = Meshes.Join([.. Enumerable.Range(0, BoxCount)
            .Select(_ =>
            {
                var x = random.NextDouble();
                var y = random.NextDouble();
                var z = random.NextDouble();
                var length = 0.2 + random.NextDouble();
                var width = 0.2 + random.NextDouble();
                return Meshes.CreateBox((x, y, z), (x + length, y + width, z + 0.2));
            })]);
        var solid = SpanField.Rasterize(positions, indices, CellSize);

        var prisms = PrismDecomposer.Decompose(solid, Tolerance);

        // Brute force over every cell center and every solid cell.
        List<(double X, double Y, double Height)> solidCenters = [];
        List<(double X, double Y, double Height)> prismCenters = [];
        for (var rowIndex = 0; rowIndex < solid.RowCount; rowIndex++)
            for (var columnIndex = 0; columnIndex < solid.ColumnCount; columnIndex++)
                for (var layerIndex = 0; layerIndex < solid.LayerCount; layerIndex++)
                {
                    (double X, double Y, double Height) center = (
                        solid.Origin.X + (columnIndex + 0.5) * CellSize,
                        solid.Origin.Y + (rowIndex + 0.5) * CellSize,
                        solid.BottomHeight + (layerIndex + 0.5) * CellSize);
                    var isInPrism = prisms.Any(prism => Contains(prism, center));
                    var isSolid = SpanFieldTests.IsSolid(
                        solid,
                        columnIndex,
                        rowIndex,
                        layerIndex);
                    if (isSolid)
                    {
                        Assert.True(isInPrism, $"Cell {center} is not covered.");
                        solidCenters.Add(center);
                    }
                    else if (isInPrism)
                        prismCenters.Add(center);
                }
        foreach (var (x, y, height) in prismCenters)
            Assert.Contains(
                solidCenters,
                solidCenter => Math.Sqrt(
                    (solidCenter.X - x) * (solidCenter.X - x)
                    + (solidCenter.Y - y) * (solidCenter.Y - y)
                    + (solidCenter.Height - height) * (solidCenter.Height - height))
                    <= Tolerance + PointTolerance);
    }

    private static bool Contains(
        ConvexPrism prism,
        (double X, double Y, double Height) point)
    {
        if (point.Height < prism.BottomHeight || point.Height > prism.TopHeight)
            return false;

        var vertices = prism.Footprint.Vertices;
        for (var vertexIndex = 0; vertexIndex < vertices.Length; vertexIndex++)
        {
            var a = vertices[vertexIndex];
            var b = vertices[(vertexIndex + 1) % vertices.Length];
            if ((b.X - a.X) * (point.Y - a.Y) - (b.Y - a.Y) * (point.X - a.X)
                < -PointTolerance)
                return false;
        }
        return true;
    }
}
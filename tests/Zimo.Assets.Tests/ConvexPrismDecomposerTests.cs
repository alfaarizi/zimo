using Zimo.Assets.Tests.Voxels;
using Zimo.Assets.Voxels;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets.Tests;

public sealed class ConvexPrismDecomposerTests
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

        var prisms = ConvexPrismDecomposer.Decompose(
            new(positions, indices),
            CellSize,
            Tolerance);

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
        var solid = HeightField.CreateFromMesh(new(positions, indices), CellSize);

        var prisms = ConvexPrismDecomposer.Decompose(
            new(positions, indices),
            CellSize,
            Tolerance);

        // Brute force over every cell center and every solid cell.
        var grid = solid.Grid;
        List<(double X, double Y, double Z)> solidCenters = [];
        List<(double X, double Y, double Z)> prismCenters = [];
        for (var cellY = 0; cellY < grid.CellCountY; cellY++)
            for (var cellX = 0; cellX < grid.CellCountX; cellX++)
                for (var cellZ = 0; cellZ < grid.CellCountZ; cellZ++)
                {
                    var (x, y) = grid.IndexToWorld(
                        new(cellX + 0.5, cellY + 0.5));
                    (double X, double Y, double Z) center
                        = (x, y, grid.GetCellMinZ(cellZ) + CellSize / 2);
                    var isInPrism = prisms.Any(prism => Contains(prism, center));
                    var isSolid
                        = HeightFieldTests.IsSolid(solid, cellX, cellY, cellZ);
                    if (isSolid)
                    {
                        Assert.True(isInPrism, $"Cell {center} is not covered.");
                        solidCenters.Add(center);
                    }
                    else if (isInPrism)
                        prismCenters.Add(center);
                }
        foreach (var (x, y, z) in prismCenters)
            Assert.Contains(
                solidCenters,
                solidCenter => Math.Sqrt(
                    (solidCenter.X - x) * (solidCenter.X - x)
                    + (solidCenter.Y - y) * (solidCenter.Y - y)
                    + (solidCenter.Z - z) * (solidCenter.Z - z))
                    <= Tolerance + PointTolerance);
    }

    [Theory]
    [InlineData(1, 0.9)]
    [InlineData(0.9, 1)]
    public void Decompose_ThreeBoxes_MergesWhatAddsTheLeastVolumeFirst(
        double firstWidth,
        double firstHeight)
    {
        // The middle box fits the tolerance with the lower or narrower first one, or
        // with the higher last one, not with both.
        var (positions, indices) = Meshes.Join(
            Meshes.CreateBox((0, 0, 0), (2, firstWidth, firstHeight)),
            Meshes.CreateBox((2, 0, 0), (2.5, 1, 1)),
            Meshes.CreateBox((2.5, 0, 0), (3, 1, 1.1)));

        var prisms = ConvexPrismDecomposer.Decompose(
            new(positions, indices),
            CellSize,
            Tolerance);

        // In cubic meters. Merged with the first box, the middle one makes it 3.82
        // or 3.71.
        Assert.Equal(3.65, prisms.Sum(ComputeVolume), 0.01);

        static double ComputeVolume(ConvexPrism3d prism)
        {
            var vertices = prism.Footprint.Vertices;
            var doubledArea = vertices
                .Zip([.. vertices[1..], vertices[0]], Point2d.Cross)
                .Sum();
            return doubledArea / 2 * (prism.MaxZ - prism.MinZ);
        }
    }

    [Fact]
    public void Decompose_ClosedHallAboveItsFloor_LeavesItsAirFree()
    {
        // A cart stands on the floor, which closes the hall below.
        var (positions, indices) = Meshes.Join(
            Meshes.CreateBox((0, 0, 0), (6, 6, 3)),
            Meshes.CreateBox((1, 1, 0), (2, 2, 1)));

        var prisms = ConvexPrismDecomposer.Decompose(
            new(positions, indices),
            CellSize,
            Tolerance,
            minHeight: CellSize);

        Assert.False(IsBlocked(4, 4, 1.5), "The air is blocked.");
        Assert.False(IsBlocked(1.5, 1.5, 2), "The air over the cart is blocked.");
        Assert.False(IsBlocked(4, 4, 0), "The floor is blocked.");
        Assert.True(IsBlocked(0, 4, 1.5), "The wall is open.");
        Assert.True(IsBlocked(4, 4, 3), "The roof is open.");
        Assert.True(IsBlocked(1, 1.5, 0.5), "The cart is open.");

        bool IsBlocked(double x, double y, double z)
            => prisms.Any(prism => Contains(prism, (x, y, z)));
    }

    private static bool Contains(
        ConvexPrism3d prism,
        (double X, double Y, double Z) point)
    {
        if (point.Z < prism.MinZ || point.Z > prism.MaxZ)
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
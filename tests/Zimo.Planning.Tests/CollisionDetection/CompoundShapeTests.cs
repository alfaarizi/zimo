using System.Collections;
using System.Collections.Immutable;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning.Tests.CollisionDetection;

public sealed class CompoundShapeTests
{
    private const int PrismCount = 40;
    private const int PoseCount = 300;
    private const int Seed = 3;

    // Meters, the scene's extent and a footprint's.
    private const double SceneSize = 6;
    private const double FootprintSize = 1.5;

    [Fact]
    public void FindIntersectingPrisms_MatchesBruteForce()
    {
        var random = new Random(Seed);
        var shape = new CompoundShape(CreatePrisms(random));
        var other = new CompoundShape(CreatePrisms(random));

        for (var poseIndex = 0; poseIndex < PoseCount; poseIndex++)
        {
            var pose = CreatePose(random);
            var otherPose = CreatePose(random);

            var intersectingPrisms
                = shape.FindIntersectingPrisms(pose, other, otherPose);

            var expectedPrismBits = new BitArray(PrismCount);
            var expectedOtherPrismBits = new BitArray(PrismCount);
            for (var prismIndex = 0; prismIndex < PrismCount; prismIndex++)
                for (
                    var otherPrismIndex = 0;
                    otherPrismIndex < PrismCount;
                    otherPrismIndex++)
                    if (Intersects(
                        shape.Prisms[prismIndex],
                        pose,
                        other.Prisms[otherPrismIndex],
                        otherPose))
                    {
                        expectedPrismBits[prismIndex] = true;
                        expectedOtherPrismBits[otherPrismIndex] = true;
                    }
            Assert.Equal(
                expectedPrismBits.HasAnySet(),
                intersectingPrisms is not null);
            if (intersectingPrisms is not var (prismBits, otherPrismBits))
                continue;

            Assert.Equal(expectedPrismBits, prismBits);
            Assert.Equal(expectedOtherPrismBits, otherPrismBits);
        }
    }

    [Fact]
    public void FindIntersectingPrisms_IsSymmetric()
    {
        var random = new Random(Seed);
        var shape = new CompoundShape(CreatePrisms(random));
        var other = new CompoundShape(CreatePrisms(random));

        for (var poseIndex = 0; poseIndex < PoseCount; poseIndex++)
        {
            var pose = CreatePose(random);
            var otherPose = CreatePose(random);

            var intersectingPrisms
                = shape.FindIntersectingPrisms(pose, other, otherPose);
            var swappedIntersectingPrisms
                = other.FindIntersectingPrisms(otherPose, shape, pose);

            Assert.Equal(
                intersectingPrisms?.PrismBits,
                swappedIntersectingPrisms?.OtherPrismBits);
            Assert.Equal(
                intersectingPrisms?.OtherPrismBits,
                swappedIntersectingPrisms?.PrismBits);
        }
    }

    // The square inscribed in the cylinder reaches from (1.3, -0.7) to (2.7, 0.7).
    [Fact]
    public void SplitAt_PrismsInAndAroundTheCylinder_SplitsOnlyThoseReachingIn()
    {
        var shape = new CompoundShape(
        [
            // Reaches in.
            CreateBox(0, 5, 0, 1, 4),
            // Inside, though across the square.
            CreateBox(1.1, 2.9, -0.2, 0.2, 4),
            // Beside the square, though partly inside.
            CreateBox(0, 5, 0.705, 0.71, 4),
            // Too high.
            CreateBox(0, 5, 0, 1, 5)
        ]);

        // A second time changes nothing.
        var cylinder = new Cylinder3d(new(new(2, 0), 1), 3, 4);
        var prisms = shape.SplitAt(cylinder).SplitAt(cylinder).Prisms;

        double[][] expectedExtents =
        [
            [2.7, 5, 0, 1, 4],
            [0, 2.7, 0.7, 1, 4],
            [0, 1.3, 0, 0.7, 4],
            [1.3, 2.7, 0, 0.7, 4],
            [1.1, 2.9, -0.2, 0.2, 4],
            [0, 5, 0.705, 0.71, 4],
            [0, 5, 0, 1, 5]
        ];
        Assert.Equal(expectedExtents.Length, prisms.Length);
        foreach (var (extents, prism) in expectedExtents.Zip(prisms))
        {
            var vertices = prism.Footprint.Vertices;
            Assert.Equal(extents[0], vertices.Min(vertex => vertex.X), 1e-12);
            Assert.Equal(extents[1], vertices.Max(vertex => vertex.X), 1e-12);
            Assert.Equal(extents[2], vertices.Min(vertex => vertex.Y), 1e-12);
            Assert.Equal(extents[3], vertices.Max(vertex => vertex.Y), 1e-12);
            Assert.Equal((3, extents[4]), (prism.MinZ, prism.MaxZ));
        }

        static ConvexPrism3d CreateBox(
            double minX,
            double maxX,
            double minY,
            double maxY,
            double maxZ)
            => new(
                new(
                [
                    new(minX, minY),
                    new(maxX, minY),
                    new(maxX, maxY),
                    new(minX, maxY)
                ]),
                3,
                maxZ);
    }

    [Fact]
    public void BoundingBoxes_Root_IsTheSmallestAroundAllPrisms()
    {
        var shape = new CompoundShape(CreatePrisms(new Random(Seed)));
        Point2d[] vertices
            = [.. shape.Prisms.SelectMany(prism => prism.Footprint.Vertices)];

        var (min, max) = shape.BoundingBoxes[0];

        Assert.Equal(vertices.Min(vertex => vertex.X), min.X);
        Assert.Equal(vertices.Min(vertex => vertex.Y), min.Y);
        Assert.Equal(shape.Prisms.Min(prism => prism.MinZ), min.Z);
        Assert.Equal(vertices.Max(vertex => vertex.X), max.X);
        Assert.Equal(vertices.Max(vertex => vertex.Y), max.Y);
        Assert.Equal(shape.Prisms.Max(prism => prism.MaxZ), max.Z);
    }

    // Fewer checks pass the box around the near two than one with the far one.
    [Fact]
    public void BoundingBoxes_TwoPrismsNearAndOneFar_JoinsTheNearFirst()
    {
        var shape = new CompoundShape(
            [CreateCube(0), CreateCube(20), CreateCube(2)]);

        // The root's children come after it.
        var widths = shape.BoundingBoxes[1..3].Select(box => box.Max.X - box.Min.X);

        Assert.Equal([1, 3], widths.Order());

        static ConvexPrism3d CreateCube(double x)
            => new(new([new(x, 0), new(x + 1, 0), new(x + 1, 1), new(x, 1)]), 0, 1);
    }

    private static ImmutableArray<ConvexPrism3d> CreatePrisms(Random random)
        => [.. Enumerable.Range(0, PrismCount).Select(_ =>
        {
            var x = SceneSize * random.NextDouble();
            var y = SceneSize * random.NextDouble();
            // From 3 to 12 points, so footprints keep from 3 to 8 vertices.
            var pointCount = 3 + random.Next(10);
            Point2d[] points = [.. Enumerable.Range(0, pointCount).Select(_ =>
                new Point2d(
                    x + FootprintSize * random.NextDouble(),
                    y + FootprintSize * random.NextDouble()))];
            var minZ = 2 * random.NextDouble();
            return new ConvexPrism3d(
                new(ConvexPolygon2d.ComputeEnclosingVertices(points)),
                minZ,
                minZ + random.NextDouble());
        })];

    private static Pose2d CreatePose(Random random)
        => new(
            SceneSize * random.NextDouble() / 2,
            SceneSize * random.NextDouble() / 2,
            2 * Math.PI * random.NextDouble());

    // Placed footprints intersect when a vertex of either lies in the other or
    // two edges cross, a test apart from separating axes.
    private static bool Intersects(
        ConvexPrism3d prism,
        Pose2d pose,
        ConvexPrism3d other,
        Pose2d otherPose)
    {
        if (prism.MaxZ < other.MinZ || other.MaxZ < prism.MinZ)
            return false;

        Point2d[] vertices
            = [.. prism.Footprint.Vertices.Select(pose.TransformPoint)];
        Point2d[] otherVertices
            = [.. other.Footprint.Vertices.Select(otherPose.TransformPoint)];
        if (vertices.Any(vertex => Contains(otherVertices, vertex))
            || otherVertices.Any(vertex => Contains(vertices, vertex)))
            return true;

        for (var vertexIndex = 0; vertexIndex < vertices.Length; vertexIndex++)
            for (
                var otherVertexIndex = 0;
                otherVertexIndex < otherVertices.Length;
                otherVertexIndex++)
                if (SegmentsCross(
                    vertices[vertexIndex],
                    vertices[(vertexIndex + 1) % vertices.Length],
                    otherVertices[otherVertexIndex],
                    otherVertices[(otherVertexIndex + 1) % otherVertices.Length]))
                    return true;
        return false;
    }

    private static bool Contains(Point2d[] polygon, Point2d point)
    {
        for (var vertexIndex = 0; vertexIndex < polygon.Length; vertexIndex++)
        {
            var a = polygon[vertexIndex];
            var b = polygon[(vertexIndex + 1) % polygon.Length];
            if ((b.X - a.X) * (point.Y - a.Y) - (b.Y - a.Y) * (point.X - a.X) < 0)
                return false;
        }
        return true;
    }

    private static bool SegmentsCross(
        Point2d start,
        Point2d end,
        Point2d otherStart,
        Point2d otherEnd)
    {
        static double Cross(Point2d origin, Point2d end, Point2d point)
            => (end.X - origin.X) * (point.Y - origin.Y)
                - (end.Y - origin.Y) * (point.X - origin.X);

        return Cross(start, end, otherStart) * Cross(start, end, otherEnd) <= 0
            && Cross(otherStart, otherEnd, start)
                * Cross(otherStart, otherEnd, end) <= 0;
    }
}
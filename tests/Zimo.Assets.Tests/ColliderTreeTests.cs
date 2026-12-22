using System.Collections.Immutable;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets.Tests;

public sealed class ColliderTreeTests
{
    private const int PrismCount = 40;
    private const int PoseCount = 300;
    private const int Seed = 3;

    // Meters, the scene's extent and a footprint's.
    private const double SceneSize = 6;
    private const double FootprintSize = 1.5;

    [Fact]
    public void FindIntersections_MatchesBruteForce()
    {
        var random = new Random(Seed);
        var tree = new ColliderTree(CreatePrisms(random));
        var other = new ColliderTree(CreatePrisms(random));

        for (var poseIndex = 0; poseIndex < PoseCount; poseIndex++)
        {
            var pose = CreatePose(random);
            var otherPose = CreatePose(random);
            var hits = new bool[PrismCount];
            var otherHits = new bool[PrismCount];

            tree.FindIntersections(pose, other, otherPose, hits, otherHits);

            var expectedHits = new bool[PrismCount];
            var expectedOtherHits = new bool[PrismCount];
            for (var prismIndex = 0; prismIndex < PrismCount; prismIndex++)
                for (
                    var otherPrismIndex = 0;
                    otherPrismIndex < PrismCount;
                    otherPrismIndex++)
                    if (Intersects(
                        tree.Prisms[prismIndex],
                        pose,
                        other.Prisms[otherPrismIndex],
                        otherPose))
                    {
                        expectedHits[prismIndex] = true;
                        expectedOtherHits[otherPrismIndex] = true;
                    }
            Assert.Equal(expectedHits, hits);
            Assert.Equal(expectedOtherHits, otherHits);
        }
    }

    [Fact]
    public void FindIntersections_IsSymmetric()
    {
        var random = new Random(Seed);
        var tree = new ColliderTree(CreatePrisms(random));
        var other = new ColliderTree(CreatePrisms(random));

        for (var poseIndex = 0; poseIndex < PoseCount; poseIndex++)
        {
            var pose = CreatePose(random);
            var otherPose = CreatePose(random);
            var hits = new bool[PrismCount];
            var otherHits = new bool[PrismCount];
            var swappedHits = new bool[PrismCount];
            var swappedOtherHits = new bool[PrismCount];

            tree.FindIntersections(pose, other, otherPose, hits, otherHits);
            other.FindIntersections(
                otherPose,
                tree,
                pose,
                swappedOtherHits,
                swappedHits);

            Assert.Equal(hits, swappedHits);
            Assert.Equal(otherHits, swappedOtherHits);
        }
    }

    [Fact]
    public void BoundingCircle_IsTheMinimumEnclosingCircle()
    {
        var tree = new ColliderTree(CreatePrisms(new Random(Seed)));
        Point2d[] vertices
            = [.. tree.Prisms.SelectMany(prism => prism.Footprint.Vertices)];

        var expected = Circle2d.CreateMinEnclosing(vertices);

        Assert.Equal(expected.Radius, tree.BoundingCircle.Radius, 1e-6);
        Assert.Equal(tree.GetNodes()[0].Circle, tree.BoundingCircle);
    }

    private static ImmutableArray<ConvexPrism> CreatePrisms(Random random)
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
            var bottomHeight = 2 * random.NextDouble();
            return new ConvexPrism(
                ConvexPolygon2d.CreateEnclosing(points),
                bottomHeight,
                bottomHeight + random.NextDouble());
        })];

    private static Pose2d CreatePose(Random random)
        => new(
            SceneSize * random.NextDouble() / 2,
            SceneSize * random.NextDouble() / 2,
            2 * Math.PI * random.NextDouble());

    // Placed footprints intersect when a vertex of either lies in the other or
    // two edges cross, a test apart from separating axes.
    private static bool Intersects(
        ConvexPrism prism,
        Pose2d pose,
        ConvexPrism other,
        Pose2d otherPose)
    {
        if (prism.TopHeight < other.BottomHeight
            || other.TopHeight < prism.BottomHeight)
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
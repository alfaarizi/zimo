using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Core.Tests.Geometry;

public sealed class ConvexPolygon2dTests
{
    private const int CloudCount = 200;
    private const int PointCount = 30;
    private const int Seed = 5;

    // Slack on a point's test against an edge, in the points' units.
    private const double EdgeTolerance = 1e-9;

    [Fact]
    public void ComputeEnclosingVertices_RandomClouds_LimitsCountAndContainsPoints()
    {
        var random = new Random(Seed);
        for (var cloudIndex = 0; cloudIndex < CloudCount; cloudIndex++)
        {
            Point2d[] points = [.. Enumerable.Range(0, PointCount)
                .Select(_ => new Point2d(random.NextDouble(), random.NextDouble()))];

            var polygon = new ConvexPolygon2d(
                ConvexPolygon2d.ComputeEnclosingVertices(points));

            Assert.InRange(
                polygon.Vertices.Length,
                ConvexPolygon2d.MinVertexCount,
                ConvexPolygon2d.MaxVertexCount);
            Assert.All(points, point => Assert.True(Contains(polygon, point)));
        }
    }

    [Fact]
    public void ComputeEnclosingVertices_NearlyStraightRun_IsStrictlyConvex()
    {
        // From a merge whose enclosing polygon kept three vertices on one line.
        Point2d[] points =
        [
            new(159.8, 341),
            new(197, 310),
            new(225.75, 287),
            new(268.93333333333334, 287),
            new(249.45000000000022, 307.8749999999998),
            new(215, 341),
            new(191, 314.41025641025647),
            new(211, 298),
            new(221, 290),
            new(288.44, 290),
            new(251, 316),
            new(191, 316)
        ];

        var polygon = new ConvexPolygon2d(
            ConvexPolygon2d.ComputeEnclosingVertices(points));

        Assert.All(points, point => Assert.True(Contains(polygon, point)));
    }

    [Fact]
    public void ComputeEnclosingVertices_NearlyVerticalRun_KeepsTheFarEnd()
    {
        // From a merge whose sorted points put the far end of a near-vertical
        // run between its two other points, so a tolerance there dropped it.
        Point2d[] points =
        [
            new(1, 37),
            new(198, 37),
            new(198, 43),
            new(197, 44),
            new(2, 44),
            new(1, 43),
            new(0.9999999999999978, 44),
            new(91, 44),
            new(91, 45),
            new(80, 47),
            new(60, 48),
            new(36, 49),
            new(15, 49),
            new(8.333333333333334, 47.666666666666664)
        ];

        var polygon = new ConvexPolygon2d(
            ConvexPolygon2d.ComputeEnclosingVertices(points));

        Assert.All(points, point => Assert.True(Contains(polygon, point)));
    }

    private static bool Contains(ConvexPolygon2d polygon, Point2d point)
    {
        var vertices = polygon.Vertices;
        for (var vertexIndex = 0; vertexIndex < vertices.Length; vertexIndex++)
        {
            var a = vertices[vertexIndex];
            var b = vertices[(vertexIndex + 1) % vertices.Length];
            var length = Math.Sqrt(
                (b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y));
            if ((b.X - a.X) * (point.Y - a.Y) - (b.Y - a.Y) * (point.X - a.X)
                < -EdgeTolerance * length)
                return false;
        }
        return true;
    }
}
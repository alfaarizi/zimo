using System.Collections.Immutable;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets;

/// <summary>
/// Represents a convex prism with precomputed bounding volumes for collision checks.
/// This class cannot be inherited.
/// </summary>
/// <remarks>
/// Collision checks test the bounding circle, covering circles, and inscribed circle,
/// before testing the exact prism.
/// </remarks>
public sealed record PrismCollider
{
    public const int MinCoveringCircleCount = 1;

    public const int MaxCoveringCircleCount = 8;

    /// <summary>Represents the minimum slab length, in meters.</summary>
    public const double MinSlabLength = 1;

    /// <summary>
    /// Represents the slab length as a fraction of the footprint width.
    /// </summary>
    public const double SlabLengthToWidthRatio = 0.5;

    // Epsilon added to each covering circle radius 
    // to account for clipping-rounding errors, in meters.
    private const double RadiusEpsilon = 1e-9;

    // Epsilon on the slab count to avoid an extra slab when the length fits exactly.
    private const double SlabCountEpsilon = 1e-9;

    public ConvexPrism Prism { get; }

    /// <summary>Gets the minimum enclosing circle of the footprint.</summary>
    public Circle2d BoundingCircle { get; }

    /// <summary>
    /// Gets the covering circles, the minimum enclosing circle of each slab along
    /// the footprint's long axis.
    /// </summary>
    public ImmutableArray<Circle2d> CoveringCircles { get; }

    /// <summary>Gets the maximum inscribed circle of the footprint.</summary>
    public Circle2d InscribedCircle { get; }

    public PrismCollider(ConvexPrism prism)
    {
        var vertices = prism.Footprint.Vertices.AsSpan();
        Prism = prism;
        BoundingCircle = Circle2d.CreateMinEnclosing(vertices);
        CoveringCircles = CreateCoveringCircles(vertices);
        InscribedCircle = Circle2d.CreateMaxInscribed(prism.Footprint);
    }

    /// <summary>
    /// Determines whether the prism placed by <paramref name="pose"/>, and the
    /// <paramref name="other"/> placed by <paramref name="otherPose"/>, overlap
    /// </summary>
    /// <remarks>
    /// Tests for collision in order of increasing cost.
    /// Rejects disjoint heights, bounding circles, or covering circles.
    /// Accepts overlapping inscribed circles.
    /// Otherwise, applies Separating Axis Theorem to the footprints.
    /// </remarks>
    public bool Intersects(Pose2d pose, PrismCollider other, Pose2d otherPose)
    {
        if (Prism.TopHeight < other.Prism.BottomHeight
            || other.Prism.TopHeight < Prism.BottomHeight)
            return false;

        // The other's shapes in this prism's frame.
        Point2d ToLocal(Point2d point)
            => pose.TransformPointInverse(otherPose.TransformPoint(point));
        Circle2d ToLocalCircle(Circle2d circle)
            => circle with { Center = ToLocal(circle.Center) };
        bool CoveringCirclesIntersect()
        {
            foreach (var otherCircle in other.CoveringCircles)
            {
                var localCircle = ToLocalCircle(otherCircle);
                foreach (var circle in CoveringCircles)
                    if (circle.Intersects(localCircle))
                        return true;
            }
            return false;
        }

        if (!BoundingCircle.Intersects(ToLocalCircle(other.BoundingCircle))
            || !CoveringCirclesIntersect())
            return false;
        if (InscribedCircle.Intersects(ToLocalCircle(other.InscribedCircle)))
            return true;

        var otherVertices = other.Prism.Footprint.Vertices;
        Span<Point2d> otherLocalVertices
            = stackalloc Point2d[otherVertices.Length];
        for (var vertexIndex = 0; vertexIndex < otherVertices.Length; vertexIndex++)
            otherLocalVertices[vertexIndex] = ToLocal(otherVertices[vertexIndex]);
        var vertices = Prism.Footprint.Vertices.AsSpan();
        return !HasSeparatingEdge(vertices, otherLocalVertices)
            && !HasSeparatingEdge(otherLocalVertices, vertices);
    }

    // Splits the footprint into slabs along the long side of its minimum-area
    // bounding rectangle, and covers each slab by its minimum enclosing circle.
    private static ImmutableArray<Circle2d> CreateCoveringCircles(
        ReadOnlySpan<Point2d> vertices)
    {
        // The minimum-area bounding rectangle has a side on some edge.
        var rectangleAxis = default(Point2d);
        var leastRectangleArea = double.MaxValue;
        for (var edgeIndex = 0; edgeIndex < vertices.Length; edgeIndex++)
        {
            var edgeStart = vertices[edgeIndex];
            var edgeEnd = vertices[(edgeIndex + 1) % vertices.Length];
            var edgeLength = double.Hypot(
                edgeEnd.X - edgeStart.X,
                edgeEnd.Y - edgeStart.Y);
            var edgeDirection = new Point2d(
                (edgeEnd.X - edgeStart.X) / edgeLength,
                (edgeEnd.Y - edgeStart.Y) / edgeLength);
            var edgeExtent = ComputeExtent(vertices, edgeDirection);
            var rectangleArea = (edgeExtent.MaxAlong - edgeExtent.MinAlong)
                * (edgeExtent.MaxAcross - edgeExtent.MinAcross);
            if (rectangleArea < leastRectangleArea)
            {
                rectangleAxis = edgeDirection;
                leastRectangleArea = rectangleArea;
            }
        }

        // The slabs run along the long side.
        // A rectangle axis along the short side turns 90 degrees.
        var rectangleExtent = ComputeExtent(vertices, rectangleAxis);
        if (rectangleExtent.MaxAlong - rectangleExtent.MinAlong
            < rectangleExtent.MaxAcross - rectangleExtent.MinAcross)
        {
            rectangleAxis = new(-rectangleAxis.Y, rectangleAxis.X);
            rectangleExtent = ComputeExtent(vertices, rectangleAxis);
        }

        var footprintLength = rectangleExtent.MaxAlong - rectangleExtent.MinAlong;
        var footprintWidth = rectangleExtent.MaxAcross - rectangleExtent.MinAcross;
        var slabLength = Math.Max(
            footprintWidth * SlabLengthToWidthRatio,
            MinSlabLength);
        var slabCount = Math.Clamp(
            (int)Math.Ceiling(footprintLength / slabLength - SlabCountEpsilon),
            MinCoveringCircleCount,
            MaxCoveringCircleCount);

        var coveringCircles = ImmutableArray.CreateBuilder<Circle2d>(slabCount);
        var reversedAxis = new Point2d(-rectangleAxis.X, -rectangleAxis.Y);
        for (var slabIndex = 0; slabIndex < slabCount; slabIndex++)
        {
            var slabStart = rectangleExtent.MinAlong
                + footprintLength * slabIndex / slabCount;
            var slabEnd = rectangleExtent.MinAlong
                + footprintLength * (slabIndex + 1) / slabCount;
            var slabPolygon = ClipToHalfPlane(
                ClipToHalfPlane(vertices, reversedAxis, -slabStart),
                rectangleAxis,
                slabEnd);
            var circle = Circle2d.CreateMinEnclosing(slabPolygon);
            coveringCircles.Add(
                circle with { Radius = circle.Radius + RadiusEpsilon });
        }

        return coveringCircles.MoveToImmutable();
    }

    // Tests whether any polygon edge has all other vertices strictly outside.
    // Both polygons are convex and counterclockwise.
    private static bool HasSeparatingEdge(
        ReadOnlySpan<Point2d> polygon,
        ReadOnlySpan<Point2d> other)
    {
        for (var edgeIndex = 0; edgeIndex < polygon.Length; edgeIndex++)
        {
            var edgeStart = polygon[edgeIndex];
            var edgeEnd = polygon[(edgeIndex + 1) % polygon.Length];
            var isSeparating = true;
            foreach (var point in other)
                isSeparating &= (edgeEnd.X - edgeStart.X) * (point.Y - edgeStart.Y)
                    - (edgeEnd.Y - edgeStart.Y) * (point.X - edgeStart.X) < 0;
            if (isSeparating)
                return true;
        }
        return false;
    }

    // Extent along the axis and along its left normal.
    private static (double MinAlong, double MaxAlong, double MinAcross,
        double MaxAcross) ComputeExtent(ReadOnlySpan<Point2d> points, Point2d axis)
    {
        double minAlong = double.MaxValue, maxAlong = double.MinValue;
        double minAcross = double.MaxValue, maxAcross = double.MinValue;
        foreach (var point in points)
        {
            var along = point.X * axis.X + point.Y * axis.Y;
            var across = point.Y * axis.X - point.X * axis.Y;
            minAlong = Math.Min(minAlong, along);
            maxAlong = Math.Max(maxAlong, along);
            minAcross = Math.Min(minAcross, across);
            maxAcross = Math.Max(maxAcross, across);
        }
        return (minAlong, maxAlong, minAcross, maxAcross);
    }

    // Clips the polygon (Sutherland-Hodgman clip) to the half-plane 
    // dot(normal, p) <= offset.
    private static Point2d[] ClipToHalfPlane(
        ReadOnlySpan<Point2d> polygon,
        Point2d normal,
        double offset)
    {
        List<Point2d> clippedPolygon = [];
        for (var edgeIndex = 0; edgeIndex < polygon.Length; edgeIndex++)
        {
            var edgeStart = polygon[edgeIndex];
            var edgeEnd = polygon[(edgeIndex + 1) % polygon.Length];
            var startDistance
                = normal.X * edgeStart.X + normal.Y * edgeStart.Y - offset;
            var endDistance
                = normal.X * edgeEnd.X + normal.Y * edgeEnd.Y - offset;
            if (startDistance <= 0)
                clippedPolygon.Add(edgeStart);

            if (startDistance < 0 && endDistance > 0
                || startDistance > 0 && endDistance < 0)
            {
                var fraction = startDistance / (startDistance - endDistance);
                clippedPolygon.Add(new(
                    edgeStart.X + fraction * (edgeEnd.X - edgeStart.X),
                    edgeStart.Y + fraction * (edgeEnd.Y - edgeStart.Y)));
            }
        }
        return [.. clippedPolygon];
    }
}
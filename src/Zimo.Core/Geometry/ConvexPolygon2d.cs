using System.Collections.Immutable;
using System.Diagnostics;
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>
/// Represents a strictly convex polygon with counterclockwise winding.
/// </summary>
/// <remarks>
/// Precomputes edge normals at construction. Based on Box2D's b2Polygon.
/// </remarks>
public readonly record struct ConvexPolygon2d
{
    /// <summary>Represents the minimum vertex count.</summary>
    public const int MinVertexCount = 3;

    /// <summary>Represents the maximum vertex count.</summary>
    /// <remarks>Matches Box2D's B2_MAX_POLYGON_VERTICES.</remarks>
    public const int MaxVertexCount = 8;

    /// <summary>Gets the vertices in counterclockwise order.</summary>
    public ImmutableArray<Point2d> Vertices { get; }

    /// <summary>
    /// Gets the unit outward edge normals in vertex order. 
    /// Normal i corresponds to the edge from vertex i to the next vertex.
    /// </summary>
    public ImmutableArray<Point2d> Normals { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="ConvexPolygon2d"/> struct.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">
    /// The number of <paramref name="vertices"/> is less than
    /// <see cref="MinVertexCount"/> or greater than <see cref="MaxVertexCount"/>.
    /// </exception>
    /// <exception cref="ArgumentException">
    /// The polygon is not strictly convex and counterclockwise.
    /// </exception>
    public ConvexPolygon2d(ReadOnlySpan<Point2d> vertices)
    {
        var vertexCount = vertices.Length;
        ArgumentOutOfRangeException.ThrowIfLessThan(
            vertexCount,
            MinVertexCount,
            nameof(vertices));
        ArgumentOutOfRangeException.ThrowIfGreaterThan(
            vertexCount,
            MaxVertexCount,
            nameof(vertices));

        var normals = ImmutableArray.CreateBuilder<Point2d>(vertexCount);
        for (var edgeIndex = 0; edgeIndex < vertexCount; edgeIndex++)
        {
            var endIndex = (edgeIndex + 1) % vertexCount;
            var edgeStart = vertices[edgeIndex];
            var edgeEnd = vertices[endIndex];

            // All non-edge vertices must lie strictly to the left of the edge. 
            // Based on b2ValidateHull.
            for (var otherIndex = 0; otherIndex < vertexCount; otherIndex++)
                if (otherIndex != edgeIndex
                    && otherIndex != endIndex
                    && Point2d.Cross(edgeStart, edgeEnd, vertices[otherIndex]) <= 0)
                    throw new ArgumentException(
                        "Not strictly convex and counterclockwise.",
                        nameof(vertices));

            var edge = edgeEnd - edgeStart;
            normals.Add(
                new Point2d(edge.Y, -edge.X) / double.Hypot(edge.X, edge.Y));
        }

        Vertices = [.. vertices];
        Normals = normals.MoveToImmutable();
    }

    /// <summary>
    /// Computes a convex hull reduced to at most <see cref="MaxVertexCount"/> vertices.
    /// </summary>
    /// <returns>
    /// The vertices in counterclockwise order. May return fewer than
    /// <see cref="MinVertexCount"/> vertices for degenerate or nearly collinear
    /// input.
    /// </returns>
    /// <remarks>
    /// Each reduction removes the edge whose extended neighboring edges add the least
    /// area. Removing nearly collinear vertices may slightly shrink the hull.
    /// </remarks>
    public static Point2d[] ComputeEnclosingVertices(ReadOnlySpan<Point2d> points)
    {
        // The vertices of two polygons, as most calls merge two.
        const int MaxStackPointCount = 2 * MaxVertexCount;

        var isOnStack = points.Length <= MaxStackPointCount;
        Span<Point2d> hullBuffer = isOnStack
            ? stackalloc Point2d[3 * points.Length]
            : new Point2d[3 * points.Length];
        Span<(double AddedArea, Point2d Apex)> edgeRemovals = isOnStack
            ? stackalloc (double, Point2d)[points.Length]
            : new (double, Point2d)[points.Length];
        var hull = ComputeConvexHull(points, hullBuffer);
        if (hull.Length <= MaxVertexCount)
            return hull.ToArray();

        for (var edgeIndex = 0; edgeIndex < hull.Length; edgeIndex++)
            edgeRemovals[edgeIndex] = ComputeEdgeRemoval(hull, edgeIndex);
        while (hull.Length > MaxVertexCount)
        {
            var removedEdgeIndex = -1;
            var minAddedArea = double.MaxValue;
            for (var edgeIndex = 0; edgeIndex < hull.Length; edgeIndex++)
                if (edgeRemovals[edgeIndex].AddedArea < minAddedArea)
                {
                    removedEdgeIndex = edgeIndex;
                    minAddedArea = edgeRemovals[edgeIndex].AddedArea;
                }

            // With more than four vertices, at least two adjacent exterior angles
            // sum to less than pi, so their neighboring edges can be extended to
            // meet.
            if (removedEdgeIndex < 0)
                throw new UnreachableException();

            var removedVertexIndex = (removedEdgeIndex + 1) % hull.Length;
            hull[removedEdgeIndex] = edgeRemovals[removedEdgeIndex].Apex;
            hull[(removedVertexIndex + 1)..].CopyTo(hull[removedVertexIndex..]);
            edgeRemovals[(removedVertexIndex + 1)..hull.Length]
                .CopyTo(edgeRemovals[removedVertexIndex..]);
            hull = hull[..^1];

            // Recomputes removal candidates affected by the new apex.
            var apexIndex = removedVertexIndex == 0
                ? removedEdgeIndex - 1
                : removedEdgeIndex;
            for (var offset = -2; offset <= 1; offset++)
            {
                var edgeIndex = (apexIndex + offset + hull.Length) % hull.Length;
                edgeRemovals[edgeIndex] = ComputeEdgeRemoval(hull, edgeIndex);
            }
        }

        // Rebuild the hull to remove collinear or reflex vertices caused by
        // rounding.
        return ComputeConvexHull(hull, stackalloc Point2d[3 * MaxVertexCount])
            .ToArray();

        // Computes the added area and apex from extending the neighboring edges.
        static (double AddedArea, Point2d Apex) ComputeEdgeRemoval(
            ReadOnlySpan<Point2d> hull,
            int edgeIndex)
        {
            var vertexCount = hull.Length;
            var previousVertex = hull[(edgeIndex + vertexCount - 1) % vertexCount];
            var edgeStart = hull[edgeIndex];
            var edgeEnd = hull[(edgeIndex + 1) % vertexCount];
            var nextVertex = hull[(edgeIndex + 2) % vertexCount];

            // Parametric intersection of the two extended neighbor edges.
            var previousEdge = edgeStart - previousVertex;
            var reversedNextEdge = edgeEnd - nextVertex;
            var edge = edgeEnd - edgeStart;
            var denominator = Point2d.Cross(previousEdge, reversedNextEdge);
            var startExtension
                = Point2d.Cross(edge, reversedNextEdge) / denominator;
            var endExtension = Point2d.Cross(edge, previousEdge) / denominator;

            // Rejects intersections that do not extend beyond both edge endpoints.
            if (startExtension is not > 0 || endExtension is not > 0)
                return (double.MaxValue, default);

            // Computes the area of the triangle formed by the removed edge and apex.
            var parallelogramArea = Math.Abs(Point2d.Cross(previousEdge, edge));
            return (
                startExtension * parallelogramArea / 2,
                edgeStart + startExtension * previousEdge);
        }

        // Computes a counterclockwise convex hull using Andrew's monotone chain.
        // Requires a buffer three times the input length.
        static Span<Point2d> ComputeConvexHull(
            ReadOnlySpan<Point2d> points,
            Span<Point2d> buffer)
        {
            var sortedPoints = buffer[..points.Length];
            points.CopyTo(sortedPoints);
            // Insertion sort is efficient for small or nearly sorted inputs.
            for (var pointIndex = 1; pointIndex < sortedPoints.Length; pointIndex++)
            {
                var point = sortedPoints[pointIndex];
                var sortedIndex = pointIndex;
                while (sortedIndex > 0
                    && sortedPoints[sortedIndex - 1].CompareTo(point) > 0)
                {
                    sortedPoints[sortedIndex] = sortedPoints[sortedIndex - 1];
                    sortedIndex--;
                }
                sortedPoints[sortedIndex] = point;
            }
            var hull = buffer.Slice(points.Length, 2 * points.Length);
            var hullCount = 0;

            foreach (var point in sortedPoints)
            {
                while (hullCount >= 2
                    && Point2d.Cross(hull[hullCount - 2], hull[hullCount - 1], point)
                        <= 0)
                    hullCount--;
                hull[hullCount++] = point;
            }

            var lowerHullCount = hullCount;
            for (
                var pointIndex = sortedPoints.Length - 2;
                pointIndex >= 0;
                pointIndex--)
            {
                var point = sortedPoints[pointIndex];
                while (hullCount > lowerHullCount
                    && Point2d.Cross(hull[hullCount - 2], hull[hullCount - 1], point)
                        <= 0)
                    hullCount--;
                hull[hullCount++] = point;
            }

            // Excludes the duplicate closing vertex.
            var vertexCount = Math.Max(hullCount - 1, 0);

            // Removes nearly collinear vertices within MinTurnSine times the preceding
            // edge length of the line through their neighbors. Based on b2ComputeHull.
            var vertexIndex = 0;
            while (vertexCount > 2 && vertexIndex < vertexCount)
            {
                var previous = hull[(vertexIndex + vertexCount - 1) % vertexCount];
                var next = hull[(vertexIndex + 1) % vertexCount];
                if (TurnsLeft(previous, hull[vertexIndex], next))
                {
                    vertexIndex++;
                    continue;
                }

                hull[(vertexIndex + 1)..vertexCount].CopyTo(hull[vertexIndex..]);
                vertexCount--;
                vertexIndex = 0;
            }
            return hull[..vertexCount];

            // Tests whether b lies to the left of the line from origin to a,
            // excluding nearly collinear points.
            static bool TurnsLeft(Point2d origin, Point2d a, Point2d b)
            {
                // Minimum sine for a left turn that is not nearly collinear.
                const double MinTurnSine = 1e-9;
                var deltaA = a - origin;
                var deltaB = b - origin;
                return Point2d.Cross(deltaA, deltaB) > MinTurnSine * Math.Sqrt(
                    Point2d.Dot(deltaA, deltaA) * Point2d.Dot(deltaB, deltaB));
            }
        }
    }

    /// <summary>
    /// Tests whether the polygons overlap or touch, with <paramref name="otherPose"/>
    /// expressed in this polygon's frame.
    /// </summary>
    /// <remarks>
    /// Uses the separating axis theorem (SAT) with both polygons' edge normals.
    /// Based on Box2D's b2FindMaxSeparation.
    /// </remarks>
    public bool Intersects(ConvexPolygon2d other, Pose2d otherPose)
    {
        var vertices = Vertices.AsSpan();
        var normals = Normals.AsSpan();
        var otherVertices = other.Vertices.AsSpan();
        var otherNormals = other.Normals.AsSpan();
        Span<Point2d> placedOtherVertices = stackalloc Point2d[otherVertices.Length];
        for (var vertexIndex = 0; vertexIndex < otherVertices.Length; vertexIndex++)
            placedOtherVertices[vertexIndex]
                = otherPose.TransformPoint(otherVertices[vertexIndex]);

        for (var edgeIndex = 0; edgeIndex < vertices.Length; edgeIndex++)
            if (IsSeparating(
                vertices[edgeIndex],
                normals[edgeIndex],
                placedOtherVertices))
                return false;
        for (var edgeIndex = 0; edgeIndex < otherVertices.Length; edgeIndex++)
            if (IsSeparating(
                placedOtherVertices[edgeIndex],
                otherPose.TransformDirection(otherNormals[edgeIndex]),
                vertices))
                return false;
        return true;

        // Tests whether all vertices lie strictly on the outward side of the edge.
        static bool IsSeparating(
            Point2d edgeStart,
            Point2d normal,
            ReadOnlySpan<Point2d> vertices)
        {
            foreach (var vertex in vertices)
                if (Point2d.Dot(normal, vertex - edgeStart) <= 0)
                    return false;
            return true;
        }
    }

    /// <summary>Clips the polygon against a line.</summary>
    /// <param name="linePoint">A point on the clipping line.</param>
    /// <param name="lineNormal">
    /// The normal pointing toward the discarded side.
    /// </param>
    /// <returns>
    /// The polygon on the retained side of the line, or <see langword="null"/>
    /// if fewer than <see cref="MinVertexCount"/> vertices remain.
    /// </returns>
    /// <remarks>
    /// Reducing the result to <see cref="MaxVertexCount"/> vertices may
    /// slightly enlarge it.
    /// </remarks>
    public ConvexPolygon2d? Clip(Point2d linePoint, Point2d lineNormal)
    {
        List<Point2d> points = [];
        for (var vertexIndex = 0; vertexIndex < Vertices.Length; vertexIndex++)
        {
            var start = Vertices[vertexIndex];
            var end = Vertices[(vertexIndex + 1) % Vertices.Length];
            var startDistance = Point2d.Dot(lineNormal, start - linePoint);
            var endDistance = Point2d.Dot(lineNormal, end - linePoint);
            if (startDistance <= 0)
                points.Add(start);
            if (startDistance * endDistance < 0)
                points.Add(start
                    + startDistance / (startDistance - endDistance) * (end - start));
        }
        return ComputeEnclosingVertices([.. points])
            is { Length: >= MinVertexCount } vertices
                ? new(vertices)
                : null;
    }

    /// <summary>
    /// Indicates whether two polygons have the same vertices in the same order.
    /// </summary>
    public bool Equals(ConvexPolygon2d other)
        => Vertices.AsSpan().SequenceEqual(other.Vertices.AsSpan());

    public override int GetHashCode()
    {
        var hash = new HashCode();
        foreach (var vertex in Vertices.AsSpan())
            hash.Add(vertex);
        return hash.ToHashCode();
    }
}
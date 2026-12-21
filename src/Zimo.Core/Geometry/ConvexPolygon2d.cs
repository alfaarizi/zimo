using System.Buffers;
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

    // Minimum sine for a left turn that is not nearly collinear.
    private const double MinTurnSine = 1e-9;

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

            var edgeLength = double.Hypot(
                edgeEnd.X - edgeStart.X,
                edgeEnd.Y - edgeStart.Y);
            normals.Add(new(
                (edgeEnd.Y - edgeStart.Y) / edgeLength,
                (edgeStart.X - edgeEnd.X) / edgeLength));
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
        var hullBuffer = ArrayPool<Point2d>.Shared.Rent(3 * points.Length);
        var edgeRemovals
            = ArrayPool<(double AddedArea, Point2d Apex)>.Shared.Rent(points.Length);
        try
        {
            var hull = ComputeConvexHull(points, hullBuffer);
            if (hull.Length <= MaxVertexCount)
                return hull.ToArray();

            for (var edgeIndex = 0; edgeIndex < hull.Length; edgeIndex++)
                edgeRemovals[edgeIndex] = ComputeEdgeRemoval(hull, edgeIndex);
            while (hull.Length > MaxVertexCount)
            {
                var removedEdgeIndex = -1;
                var leastAddedArea = double.MaxValue;
                for (var edgeIndex = 0; edgeIndex < hull.Length; edgeIndex++)
                    if (edgeRemovals[edgeIndex].AddedArea < leastAddedArea)
                    {
                        removedEdgeIndex = edgeIndex;
                        leastAddedArea = edgeRemovals[edgeIndex].AddedArea;
                    }

                // A valid removal exists for a strictly convex hull with more than
                // four vertices. Some adjacent exterior angles sum to less than pi.
                if (removedEdgeIndex < 0)
                    throw new UnreachableException();

                var removedVertexIndex = (removedEdgeIndex + 1) % hull.Length;
                hull[removedEdgeIndex] = edgeRemovals[removedEdgeIndex].Apex;
                hull[(removedVertexIndex + 1)..].CopyTo(hull[removedVertexIndex..]);
                edgeRemovals.AsSpan((removedVertexIndex + 1)..hull.Length)
                    .CopyTo(edgeRemovals.AsSpan(removedVertexIndex));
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

            // Recomputes the hull to remove collinear or reflex vertices caused by
            // rounding.
            return ComputeConvexHull(hull, stackalloc Point2d[3 * MaxVertexCount])
                .ToArray();
        }
        finally
        {
            ArrayPool<Point2d>.Shared.Return(hullBuffer);
            ArrayPool<(double, Point2d)>.Shared.Return(edgeRemovals);
        }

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
            var previousEdgeX = edgeStart.X - previousVertex.X;
            var previousEdgeY = edgeStart.Y - previousVertex.Y;
            var reversedNextEdgeX = edgeEnd.X - nextVertex.X;
            var reversedNextEdgeY = edgeEnd.Y - nextVertex.Y;
            var edgeX = edgeEnd.X - edgeStart.X;
            var edgeY = edgeEnd.Y - edgeStart.Y;
            var denominator = previousEdgeX * reversedNextEdgeY
                - previousEdgeY * reversedNextEdgeX;
            var startExtension = (edgeX * reversedNextEdgeY
                - edgeY * reversedNextEdgeX) / denominator;
            var endExtension = (edgeX * previousEdgeY
                - edgeY * previousEdgeX) / denominator;

            // Rejects intersections that do not extend beyond both edge endpoints.
            if (startExtension is not > 0 || endExtension is not > 0)
                return (double.MaxValue, default);

            // Computes the area of the triangle formed by the removed edge and apex.
            var parallelogramArea
                = Math.Abs(previousEdgeX * edgeY - previousEdgeY * edgeX);
            return (
                startExtension * parallelogramArea / 2,
                new(
                    edgeStart.X + startExtension * previousEdgeX,
                    edgeStart.Y + startExtension * previousEdgeY));
        }

        // Computes a counterclockwise convex hull using Andrew's monotone chain.
        // Requires a buffer three times the input length.
        static Span<Point2d> ComputeConvexHull(
            ReadOnlySpan<Point2d> points,
            Span<Point2d> buffer)
        {
            var sortedPoints = buffer[..points.Length];
            points.CopyTo(sortedPoints);
            for (var pointIndex = 1; pointIndex < sortedPoints.Length; pointIndex++)
                if (sortedPoints[pointIndex - 1].CompareTo(sortedPoints[pointIndex])
                    > 0)
                {
                    sortedPoints.Sort();
                    break;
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
                var (deltaAX, deltaAY) = (a.X - origin.X, a.Y - origin.Y);
                var (deltaBX, deltaBY) = (b.X - origin.X, b.Y - origin.Y);
                return Point2d.Cross(origin, a, b) > MinTurnSine * Math.Sqrt(
                    (deltaAX * deltaAX + deltaAY * deltaAY)
                        * (deltaBX * deltaBX + deltaBY * deltaBY));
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
        var (cosine, sine) = (otherPose.CosTheta, otherPose.SinTheta);
        for (var edgeIndex = 0; edgeIndex < otherVertices.Length; edgeIndex++)
        {
            var (x, y) = otherNormals[edgeIndex];
            if (IsSeparating(
                placedOtherVertices[edgeIndex],
                new(cosine * x + sine * y, -sine * x + cosine * y),
                vertices))
                return false;
        }
        return true;

        // Tests whether all vertices lie strictly on the outward side of the edge.
        static bool IsSeparating(
            Point2d edgeStart,
            Point2d normal,
            ReadOnlySpan<Point2d> vertices)
        {
            foreach (var vertex in vertices)
            {
                var distance = normal.X * (vertex.X - edgeStart.X)
                    + normal.Y * (vertex.Y - edgeStart.Y);
                if (distance <= 0)
                    return false;
            }
            return true;
        }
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
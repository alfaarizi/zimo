using System.Collections.Immutable;
using System.Diagnostics;
using Zimo.Core.Numerics;

namespace Zimo.Core.Geometry;

/// <summary>
/// Represents a strictly convex polygon with counterclockwise winding.
/// </summary>
/// <remarks>
/// Edge normals are computed once, at construction. Based on Box2D's b2Polygon.
/// </remarks>
public readonly record struct ConvexPolygon2d
{
    public const int MinVertexCount = 3;

    /// <summary>Represents the maximum number of vertices.</summary>
    /// <remarks>Matches B2_MAX_POLYGON_VERTICES in Box2D.</remarks>
    public const int MaxVertexCount = 8;

    // Minimum sine of a non-collinear left turn.
    private const double MinTurnSine = 1e-9;

    /// <summary>Gets the vertices in counterclockwise order.</summary>
    public ImmutableArray<Point2d> Vertices { get; }

    /// <summary>
    /// Gets the unit outward normal of edge i, which runs from vertex i to i + 1.
    /// </summary>
    public ImmutableArray<Point2d> Normals { get; }

    /// <summary>
    /// Initializes a new instance of the <see cref="ConvexPolygon2d"/> struct.
    /// </summary>
    /// <param name="vertices">The vertices, in counterclockwise order.</param>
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

            // Others must lie strictly left of the edge. Based on b2ValidateHull.
            for (var otherIndex = 0; otherIndex < vertexCount; otherIndex++)
                if (otherIndex != edgeIndex
                    && otherIndex != endIndex
                    && Cross(edgeStart, edgeEnd, vertices[otherIndex]) <= 0)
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
    /// Computes the convex hull of a set of points, reduced to at most
    /// <see cref="MaxVertexCount"/> vertices.
    /// </summary>
    /// <returns>A convex polygon that contains every point.</returns>
    /// <exception cref="ArgumentException">
    /// The convex hull of <paramref name="points"/> has fewer than
    /// <see cref="MinVertexCount"/> vertices.
    /// </exception>
    /// <remarks>
    /// Each reduction step removes the edge whose two neighbor edges, extended to
    /// meet, add the least area.
    /// </remarks>
    public static ConvexPolygon2d CreateEnclosing(ReadOnlySpan<Point2d> points)
    {
        var convexHull = ComputeConvexHull(points);
        if (convexHull.Length <= MaxVertexCount)
            return new(convexHull);

        List<Point2d> hull = [.. convexHull];
        while (hull.Count > MaxVertexCount)
        {
            var vertexCount = hull.Count;
            var bestEdgeIndex = -1;
            var leastAddedArea = double.MaxValue;
            var bestApex = default(Point2d);

            for (var edgeIndex = 0; edgeIndex < vertexCount; edgeIndex++)
            {
                var previousIndex = (edgeIndex + vertexCount - 1) % vertexCount;
                var previousVertex = hull[previousIndex];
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

                // Valid only when the neighbors meet beyond both ends.
                if (startExtension is not > 0 || endExtension is not > 0)
                    continue;

                // Area of the triangle edge start, apex, edge end.
                var parallelogramArea
                    = Math.Abs(previousEdgeX * edgeY - previousEdgeY * edgeX);
                var addedArea = startExtension * parallelogramArea / 2;
                if (addedArea < leastAddedArea)
                {
                    bestEdgeIndex = edgeIndex;
                    leastAddedArea = addedArea;
                    bestApex = new(
                        edgeStart.X + startExtension * previousEdgeX,
                        edgeStart.Y + startExtension * previousEdgeY);
                }
            }

            // Exterior angles sum to 2 pi. Past 4 vertices, some two adjacent
            // exterior angles sum under pi, so the neighbors of the edge between
            // those two vertices meet.
            if (bestEdgeIndex < 0)
                throw new UnreachableException();

            hull[bestEdgeIndex] = bestApex;
            hull.RemoveAt((bestEdgeIndex + 1) % vertexCount);
        }

        // A second hull drops any vertex that rounding in the apexes left
        // collinear or reflex.
        return new(ComputeConvexHull([.. hull]));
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

    // Computes a counterclockwise convex hull using Andrew's monotone chain.
    private static Point2d[] ComputeConvexHull(ReadOnlySpan<Point2d> points)
    {
        var sortedPoints = points.ToArray();
        Array.Sort(
            sortedPoints,
            static (a, b) => (a.X, a.Y).CompareTo((b.X, b.Y)));
        var hull = new Point2d[2 * sortedPoints.Length];
        var hullCount = 0;

        foreach (var point in sortedPoints)
        {
            while (hullCount >= 2
                && Cross(hull[hullCount - 2], hull[hullCount - 1], point) <= 0)
                hullCount--;
            hull[hullCount++] = point;
        }

        var lowerHullCount = hullCount;
        for (var pointIndex = sortedPoints.Length - 2; pointIndex >= 0; pointIndex--)
        {
            var point = sortedPoints[pointIndex];
            while (hullCount > lowerHullCount
                && Cross(hull[hullCount - 2], hull[hullCount - 1], point) <= 0)
                hullCount--;
            hull[hullCount++] = point;
        }

        // Excludes the duplicate closing vertex.
        var vertexCount = Math.Max(hullCount - 1, 0);

        // Removes nearly collinear vertices, based on b2ComputeHull.
        // Each removed vertex lies within MinTurnSine times the preceding
        // edge length (of the line) through its neighbors.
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

            hull.AsSpan(vertexIndex + 1, vertexCount - vertexIndex - 1)
                .CopyTo(hull.AsSpan(vertexIndex));
            vertexCount--;
            vertexIndex = 0;
        }
        return hull[..vertexCount];
    }

    // Tests whether b lies to the left of the line from origin to a,
    // excluding nearly collinear points.
    private static bool TurnsLeft(Point2d origin, Point2d a, Point2d b)
    {
        var (deltaAX, deltaAY) = (a.X - origin.X, a.Y - origin.Y);
        var (deltaBX, deltaBY) = (b.X - origin.X, b.Y - origin.Y);
        return Cross(origin, a, b) > MinTurnSine * Math.Sqrt(
            (deltaAX * deltaAX + deltaAY * deltaAY)
                * (deltaBX * deltaBX + deltaBY * deltaBY));
    }

    // Computes the 2D cross product of vectors from origin to a and b.
    // Positive when b lies to the left of the line from origin to a.
    private static double Cross(Point2d origin, Point2d a, Point2d b)
        => (a.X - origin.X) * (b.Y - origin.Y)
            - (a.Y - origin.Y) * (b.X - origin.X);
}
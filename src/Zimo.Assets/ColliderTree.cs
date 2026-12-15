using System.Collections.Immutable;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets;

/// <summary>
/// Represents a bounding circle hierarchy for intersection tests 
/// between convex prisms.
/// </summary>
/// <remarks>
/// Each node bounds its prisms' footprints and height range.
/// Traversal splits the larger non-leaf node and tests leaf pairs using SAT.
/// Based on OBBTree and Box2D's b2CollidePolygons.
/// </remarks>
public sealed class ColliderTree
{
    // Bounds the traversal stack for two median-split trees of up to 
    // 31 levels each.
    private const int StackCapacity = 64;

    // Inflates circle radii to account for rounding, in meters.
    private const double RadiusEpsilon = 1e-9;

    // Ensures deterministic tree construction.
    private const int ShuffleSeed = 1;

    // Stores sibling nodes at consecutive indices.
    private readonly double[] _centerXs;
    private readonly double[] _centerYs;
    private readonly double[] _radii;
    private readonly double[] _bottomHeights;
    private readonly double[] _topHeights;
    private readonly int[] _firstChildIndices;
    private readonly int[] _prismIndices;

    /// <summary>Gets the prisms in their original order.</summary>
    public ImmutableArray<ConvexPrism> Prisms { get; }

    /// <summary>Gets the minimum enclosing circle of all prism footprints.</summary>
    public Circle2d BoundingCircle
        => _radii.Length == 0
            ? default
            : new(new(_centerXs[0], _centerYs[0]), _radii[0]);

    /// <summary>
    /// Initializes a new instance of the <see cref="ColliderTree"/> class.
    /// </summary>
    /// <remarks>
    /// Recursively splits prisms at the median of their circle centers
    /// along the axis of greatest spread.
    /// </remarks>
    public ColliderTree(ImmutableArray<ConvexPrism> prisms)
    {
        Prisms = prisms;
        var nodeCount = Math.Max(2 * prisms.Length - 1, 0);
        _centerXs = new double[nodeCount];
        _centerYs = new double[nodeCount];
        _radii = new double[nodeCount];
        _bottomHeights = new double[nodeCount];
        _topHeights = new double[nodeCount];
        _firstChildIndices = new int[nodeCount];
        _prismIndices = new int[nodeCount];
        if (nodeCount == 0)
            return;

        var circles = new Circle2d[prisms.Length];
        for (var prismIndex = 0; prismIndex < prisms.Length; prismIndex++)
            circles[prismIndex] = Circle2d.CreateMinEnclosing(
                prisms[prismIndex].Footprint.Vertices.AsSpan());
        int[] prismIndices = [.. Enumerable.Range(0, prisms.Length)];
        var keys = new double[prisms.Length];
        var vertices = new Point2d[
            prisms.Sum(prism => prism.Footprint.Vertices.Length)];
        var random = new Random(ShuffleSeed);
        var nextNodeIndex = 1;
        Build(0, 0, prisms.Length);

        void Build(int nodeIndex, int start, int end)
        {
            if (end - start == 1)
            {
                var prismIndex = prismIndices[start];
                var (center, radius) = circles[prismIndex];
                SetNode(
                    nodeIndex,
                    center.X,
                    center.Y,
                    radius + RadiusEpsilon,
                    prisms[prismIndex].BottomHeight,
                    prisms[prismIndex].TopHeight);
                _firstChildIndices[nodeIndex] = -1;
                _prismIndices[nodeIndex] = prismIndex;
                return;
            }

            var (minX, maxX) = (double.MaxValue, double.MinValue);
            var (minY, maxY) = (double.MaxValue, double.MinValue);
            for (var index = start; index < end; index++)
            {
                var (x, y) = circles[prismIndices[index]].Center;
                (minX, maxX) = (Math.Min(minX, x), Math.Max(maxX, x));
                (minY, maxY) = (Math.Min(minY, y), Math.Max(maxY, y));
            }
            var isSplitAlongX = maxX - minX >= maxY - minY;
            for (var index = start; index < end; index++)
            {
                var center = circles[prismIndices[index]].Center;
                keys[index] = isSplitAlongX ? center.X : center.Y;
            }
            keys.AsSpan(start, end - start)
                .Sort(prismIndices.AsSpan(start, end - start));

            var firstChildIndex = nextNodeIndex;
            var secondChildIndex = firstChildIndex + 1;
            nextNodeIndex += 2;
            var middle = (start + end) / 2;
            Build(firstChildIndex, start, middle);
            Build(secondChildIndex, middle, end);
            _firstChildIndices[nodeIndex] = firstChildIndex;
            _prismIndices[nodeIndex] = -1;

            var vertexCount = 0;
            for (var index = start; index < end; index++)
            {
                var footprint = prisms[prismIndices[index]].Footprint.Vertices;
                footprint.CopyTo(vertices, vertexCount);
                vertexCount += footprint.Length;
            }
            var nodeVertices = vertices.AsSpan(0, vertexCount);
            // Shuffles vertices for Welzl's expected linear-time complexity.
            random.Shuffle(nodeVertices);
            var circle = Circle2d.CreateMinEnclosing(nodeVertices);
            SetNode(
                nodeIndex,
                circle.Center.X,
                circle.Center.Y,
                circle.Radius + RadiusEpsilon,
                Math.Min(
                    _bottomHeights[firstChildIndex],
                    _bottomHeights[secondChildIndex]),
                Math.Max(
                    _topHeights[firstChildIndex],
                    _topHeights[secondChildIndex]));
        }
    }

    /// <summary>Gets the node bounds, starting with the root.</summary>
    public ColliderTreeNode[] GetNodes()
    {
        var nodes = new ColliderTreeNode[_radii.Length];
        for (var nodeIndex = 0; nodeIndex < nodes.Length; nodeIndex++)
            nodes[nodeIndex] = new(
                new(
                    new(_centerXs[nodeIndex], _centerYs[nodeIndex]),
                    _radii[nodeIndex]),
                _bottomHeights[nodeIndex],
                _topHeights[nodeIndex]);
        return nodes;
    }

    /// <summary>
    /// Marks intersecting prisms in both trees at their specified poses.
    /// </summary>
    /// <param name="pose">The pose of this tree.</param>
    /// <param name="other">The other tree.</param>
    /// <param name="otherPose">The pose of the other tree.</param>
    /// <param name="hits">Intersection flags for this tree's prisms.</param>
    /// <param name="otherHits">Intersection flags for the other tree's prisms.</param>
    /// <remarks>
    /// Touching prisms count as intersecting. Existing flags are not cleared.
    /// </remarks>
    public void FindIntersections(
        Pose2d pose,
        ColliderTree other,
        Pose2d otherPose,
        Span<bool> hits,
        Span<bool> otherHits)
    {
        if (_radii.Length == 0 || other._radii.Length == 0)
            return;

        // Computes the relative rotation and translation between the trees.
        var cosine = pose.CosTheta * otherPose.CosTheta
            + pose.SinTheta * otherPose.SinTheta;
        var sine = pose.CosTheta * otherPose.SinTheta
            - pose.SinTheta * otherPose.CosTheta;
        var deltaX = otherPose.X - pose.X;
        var deltaY = otherPose.Y - pose.Y;
        var offsetX = pose.CosTheta * deltaX - pose.SinTheta * deltaY;
        var offsetY = pose.SinTheta * deltaX + pose.CosTheta * deltaY;

        Span<(int NodeIndex, int OtherNodeIndex)> stack
            = stackalloc (int, int)[StackCapacity];
        var stackCount = 0;
        stack[stackCount++] = (0, 0);
        while (stackCount > 0)
        {
            var (nodeIndex, otherNodeIndex) = stack[--stackCount];
            if (_topHeights[nodeIndex] < other._bottomHeights[otherNodeIndex]
                || other._topHeights[otherNodeIndex] < _bottomHeights[nodeIndex])
                continue;

            var otherX = other._centerXs[otherNodeIndex];
            var otherY = other._centerYs[otherNodeIndex];
            var gapX
                = offsetX + cosine * otherX + sine * otherY - _centerXs[nodeIndex];
            var gapY
                = offsetY - sine * otherX + cosine * otherY - _centerYs[nodeIndex];
            var radiusSum = _radii[nodeIndex] + other._radii[otherNodeIndex];
            if (gapX * gapX + gapY * gapY > radiusSum * radiusSum)
                continue;

            var firstChildIndex = _firstChildIndices[nodeIndex];
            var otherFirstChildIndex = other._firstChildIndices[otherNodeIndex];
            if (firstChildIndex < 0 && otherFirstChildIndex < 0)
            {
                var prismIndex = _prismIndices[nodeIndex];
                var otherPrismIndex = other._prismIndices[otherNodeIndex];
                if (Intersects(
                    Prisms[prismIndex].Footprint,
                    other.Prisms[otherPrismIndex].Footprint,
                    cosine,
                    sine,
                    offsetX,
                    offsetY))
                {
                    hits[prismIndex] = true;
                    otherHits[otherPrismIndex] = true;
                }
                continue;
            }

            // Splits the larger non-leaf node.
            if (otherFirstChildIndex < 0
                || firstChildIndex >= 0
                    && _radii[nodeIndex] >= other._radii[otherNodeIndex])
            {
                stack[stackCount++] = (firstChildIndex + 1, otherNodeIndex);
                stack[stackCount++] = (firstChildIndex, otherNodeIndex);
            }
            else
            {
                stack[stackCount++] = (nodeIndex, otherFirstChildIndex + 1);
                stack[stackCount++] = (nodeIndex, otherFirstChildIndex);
            }
        }
    }

    private void SetNode(
        int nodeIndex,
        double centerX,
        double centerY,
        double radius,
        double bottomHeight,
        double topHeight)
    {
        _centerXs[nodeIndex] = centerX;
        _centerYs[nodeIndex] = centerY;
        _radii[nodeIndex] = radius;
        _bottomHeights[nodeIndex] = bottomHeight;
        _topHeights[nodeIndex] = topHeight;
    }

    // Tests footprint intersection using SAT, based on 
    // Box2D's b2FindMaxSeparation.
    private static bool Intersects(
        ConvexPolygon2d footprint,
        ConvexPolygon2d otherFootprint,
        double cosine,
        double sine,
        double offsetX,
        double offsetY)
    {
        var vertices = footprint.Vertices.AsSpan();
        var normals = footprint.Normals.AsSpan();
        var otherVertices = otherFootprint.Vertices.AsSpan();
        var otherNormals = otherFootprint.Normals.AsSpan();
        Span<Point2d> placedVertices = stackalloc Point2d[otherVertices.Length];
        for (var vertexIndex = 0; vertexIndex < otherVertices.Length; vertexIndex++)
        {
            var (x, y) = otherVertices[vertexIndex];
            placedVertices[vertexIndex] = new(
                offsetX + cosine * x + sine * y,
                offsetY - sine * x + cosine * y);
        }

        for (var edgeIndex = 0; edgeIndex < vertices.Length; edgeIndex++)
            if (IsSeparating(
                vertices[edgeIndex],
                normals[edgeIndex],
                placedVertices))
                return false;
        for (var edgeIndex = 0; edgeIndex < otherVertices.Length; edgeIndex++)
        {
            var (x, y) = otherNormals[edgeIndex];
            if (IsSeparating(
                placedVertices[edgeIndex],
                new(cosine * x + sine * y, -sine * x + cosine * y),
                vertices))
                return false;
        }
        return true;
    }

    // Tests whether all vertices lie strictly outside the edge.
    private static bool IsSeparating(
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
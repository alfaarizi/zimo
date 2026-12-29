using System.Collections.Immutable;
using System.Runtime.InteropServices;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Planning.CollisionDetection;

/// <summary>Represents convex prisms in a bounding cylinder hierarchy.</summary>
/// <remarks>
/// Each node bounds its prisms' footprints and height range. Traversal splits the
/// larger non-leaf node and tests leaf pairs using SAT. Based on Bullet's
/// btCompoundShape, OBBTree, and Box2D's b2CollidePolygons.
/// </remarks>
public sealed class CompoundShape
{
    // Bounds the traversal stack for two median-split trees of up to 31 levels each.
    private const int StackCapacity = 64;

    // Inflates circle radii to account for rounding, in meters.
    private const double RadiusEpsilon = 1e-9;

    // Ensures deterministic tree construction.
    private const int ShuffleSeed = 1;

    // Stores sibling nodes at consecutive indices.
    private readonly Cylinder3d[] _boundingCylinders;
    private readonly int[] _firstChildIndices;
    private readonly int[] _prismIndices;

    /// <summary>Gets the prisms in their original order.</summary>
    public ImmutableArray<ConvexPrism3d> Prisms { get; }

    /// <summary>Gets the bounding circle of all prism footprints.</summary>
    public Circle2d BoundingCircle
        => _boundingCylinders.Length == 0
            ? default
            : _boundingCylinders[0].Footprint;

    /// <summary>
    /// Gets the nodes' bounding cylinders, starting with the root.
    /// </summary>
    public ImmutableArray<Cylinder3d> BoundingCylinders
        => ImmutableCollectionsMarshal.AsImmutableArray(_boundingCylinders);

    /// <summary>
    /// Initializes a new instance of the <see cref="CompoundShape"/> class.
    /// </summary>
    /// <remarks>
    /// Recursively splits prisms at the median of their circle centers
    /// along the axis of greatest spread.
    /// </remarks>
    public CompoundShape(ImmutableArray<ConvexPrism3d> prisms)
    {
        Prisms = prisms;
        var nodeCount = Math.Max(2 * prisms.Length - 1, 0);
        _boundingCylinders = new Cylinder3d[nodeCount];
        _firstChildIndices = new int[nodeCount];
        _prismIndices = new int[nodeCount];
        if (nodeCount == 0)
            return;

        var circles = new Circle2d[prisms.Length];
        for (var prismIndex = 0; prismIndex < prisms.Length; prismIndex++)
            circles[prismIndex] = Circle2d.CreateMinEnclosing(
                prisms[prismIndex].Footprint.Vertices.AsSpan());
        // Stores prism indices in tree order, with a contiguous range per node.
        int[] prismOrder = [.. Enumerable.Range(0, prisms.Length)];
        var splitCoordinates = new double[prisms.Length];
        var vertexBuffer = new Point2d[
            prisms.Sum(prism => prism.Footprint.Vertices.Length)];
        var random = new Random(ShuffleSeed);
        var nextNodeIndex = 1;
        Build(0, 0, prisms.Length);

        void Build(int nodeIndex, int orderStart, int orderEnd)
        {
            if (orderEnd - orderStart == 1)
            {
                var prismIndex = prismOrder[orderStart];
                var (center, radius) = circles[prismIndex];
                _boundingCylinders[nodeIndex] = new(
                    new(center, radius + RadiusEpsilon),
                    prisms[prismIndex].MinZ,
                    prisms[prismIndex].MaxZ);
                _firstChildIndices[nodeIndex] = -1;
                _prismIndices[nodeIndex] = prismIndex;
                return;
            }

            var (minX, maxX) = (double.MaxValue, double.MinValue);
            var (minY, maxY) = (double.MaxValue, double.MinValue);
            for (var orderIndex = orderStart; orderIndex < orderEnd; orderIndex++)
            {
                var (x, y) = circles[prismOrder[orderIndex]].Center;
                (minX, maxX) = (Math.Min(minX, x), Math.Max(maxX, x));
                (minY, maxY) = (Math.Min(minY, y), Math.Max(maxY, y));
            }
            var isSplitAlongX = maxX - minX >= maxY - minY;
            for (var orderIndex = orderStart; orderIndex < orderEnd; orderIndex++)
            {
                var center = circles[prismOrder[orderIndex]].Center;
                splitCoordinates[orderIndex] = isSplitAlongX ? center.X : center.Y;
            }
            splitCoordinates.AsSpan(orderStart, orderEnd - orderStart)
                .Sort(prismOrder.AsSpan(orderStart, orderEnd - orderStart));

            var firstChildIndex = nextNodeIndex;
            var secondChildIndex = firstChildIndex + 1;
            nextNodeIndex += 2;
            var orderMiddle = (orderStart + orderEnd) / 2;
            Build(firstChildIndex, orderStart, orderMiddle);
            Build(secondChildIndex, orderMiddle, orderEnd);
            _firstChildIndices[nodeIndex] = firstChildIndex;
            _prismIndices[nodeIndex] = -1;

            var vertexCount = 0;
            for (var orderIndex = orderStart; orderIndex < orderEnd; orderIndex++)
            {
                var footprint = prisms[prismOrder[orderIndex]].Footprint.Vertices;
                footprint.CopyTo(vertexBuffer, vertexCount);
                vertexCount += footprint.Length;
            }
            var nodeVertices = vertexBuffer.AsSpan(0, vertexCount);
            // Shuffles vertices for Welzl's expected linear-time complexity.
            random.Shuffle(nodeVertices);
            var circle = Circle2d.CreateMinEnclosing(nodeVertices);
            var firstChild = _boundingCylinders[firstChildIndex];
            var secondChild = _boundingCylinders[secondChildIndex];
            _boundingCylinders[nodeIndex] = new(
                circle with { Radius = circle.Radius + RadiusEpsilon },
                Math.Min(firstChild.MinZ, secondChild.MinZ),
                Math.Max(firstChild.MaxZ, secondChild.MaxZ));
        }
    }

    /// <summary>
    /// Splits prisms along the edges of a square inside the cylinder's footprint
    /// to isolate the portions fully contained in the cylinder.
    /// </summary>
    /// <param name="cylinder">The cylinder defining the region to isolate.</param>
    /// <returns>
    /// A new shape with each prism split only if a fully contained portion
    /// can be isolated.
    /// </returns>
    public CompoundShape SplitAt(Cylinder3d cylinder)
    {
        // Slightly below 1/√2 to keep the corners inside the circle
        // despite rounding.
        const double HalfWidthToRadiusRatio = 0.7;

        var (center, radius) = cylinder.Footprint;
        return new([.. Prisms.SelectMany(SplitPrism)]);

        IEnumerable<ConvexPrism3d> SplitPrism(ConvexPrism3d prism)
        {
            var inside = prism;
            List<ConvexPrism3d> parts = [];
            Point2d[] normals = [new(1, 0), new(0, 1), new(-1, 0), new(0, -1)];
            foreach (var normal in normals)
            {
                if (cylinder.Contains(inside))
                    break;

                var edgePoint = center + HalfWidthToRadiusRatio * radius * normal;
                if (inside.Footprint.Clip(edgePoint, -1 * normal) is { } outside)
                    parts.Add(new(outside, prism.MinZ, prism.MaxZ));
                if (inside.Footprint.Clip(edgePoint, normal) is not { } remaining)
                    return [prism];

                inside = new(remaining, prism.MinZ, prism.MaxZ);
            }
            return cylinder.Contains(inside) ? [.. parts, inside] : [prism];
        }
    }

    /// <summary>
    /// Finds the indices of prisms fully contained in any of the cylinders.
    /// </summary>
    public IReadOnlySet<int> FindPrismsInside(params Cylinder3d[] cylinders)
        => Enumerable.Range(0, Prisms.Length)
            .Where(prismIndex => cylinders.Any(
                cylinder => cylinder.Contains(Prisms[prismIndex])))
            .ToHashSet();

    /// <summary>
    /// Collects the indices of intersecting prisms in both shapes.
    /// </summary>
    /// <param name="pose">The pose of this shape.</param>
    /// <param name="other">The shape to test against.</param>
    /// <param name="otherPose">The pose of the other shape.</param>
    /// <param name="collidingPrismIndices">
    /// The set that receives intersecting prism indices for this shape.
    /// </param>
    /// <param name="otherCollidingPrismIndices">
    /// The set that receives intersecting prism indices for the other shape.
    /// </param>
    /// <param name="ignoredPrismIndices">
    /// The prism indices of this shape that may touch those in
    /// <paramref name="ignoredOtherPrismIndices"/>, if any.
    /// </param>
    /// <param name="ignoredOtherPrismIndices">
    /// The prism indices of the other shape that may touch those in
    /// <paramref name="ignoredPrismIndices"/>, if any.
    /// </param>
    /// <remarks>
    /// Touching counts as intersection. Both sets retain their existing entries.
    /// </remarks>
    public void FindIntersections(
        Pose2d pose,
        CompoundShape other,
        Pose2d otherPose,
        HashSet<int> collidingPrismIndices,
        HashSet<int> otherCollidingPrismIndices,
        IReadOnlySet<int>? ignoredPrismIndices = null,
        IReadOnlySet<int>? ignoredOtherPrismIndices = null)
    {
        if (_boundingCylinders.Length == 0 || other._boundingCylinders.Length == 0)
            return;

        var relativePose = pose.InverseTransformPose(otherPose);

        Span<(int NodeIndex, int OtherNodeIndex)> stack
            = stackalloc (int, int)[StackCapacity];
        var stackCount = 0;
        stack[stackCount++] = (0, 0);
        while (stackCount > 0)
        {
            var (nodeIndex, otherNodeIndex) = stack[--stackCount];
            ref readonly var boundingCylinder = ref _boundingCylinders[nodeIndex];
            ref readonly var otherBoundingCylinder
                = ref other._boundingCylinders[otherNodeIndex];
            if (!boundingCylinder.Intersects(
                in otherBoundingCylinder,
                in relativePose))
                continue;

            var firstChildIndex = _firstChildIndices[nodeIndex];
            var otherFirstChildIndex = other._firstChildIndices[otherNodeIndex];
            if (firstChildIndex < 0 && otherFirstChildIndex < 0)
            {
                var prismIndex = _prismIndices[nodeIndex];
                var otherPrismIndex = other._prismIndices[otherNodeIndex];
                if (!(ignoredOtherPrismIndices?.Contains(otherPrismIndex) == true
                        && ignoredPrismIndices?.Contains(prismIndex) == true)
                    && Prisms[prismIndex].Footprint.Intersects(
                        other.Prisms[otherPrismIndex].Footprint,
                        relativePose))
                {
                    collidingPrismIndices.Add(prismIndex);
                    otherCollidingPrismIndices.Add(otherPrismIndex);
                }
                continue;
            }

            // Splits the larger non-leaf node.
            if (otherFirstChildIndex < 0
                || firstChildIndex >= 0
                    && boundingCylinder.Footprint.Radius
                        >= otherBoundingCylinder.Footprint.Radius)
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
}
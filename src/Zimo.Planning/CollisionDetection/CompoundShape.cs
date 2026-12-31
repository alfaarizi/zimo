using System.Collections;
using System.Collections.Immutable;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Planning.CollisionDetection;

/// <summary>Represents convex prisms in a bounding box tree.</summary>
/// <remarks>
/// Each node bounds its prisms. Traversal splits the non-leaf node with the larger
/// surface area and tests leaf pairs using SAT. Based on Bullet's btCompoundShape
/// and btDbvt, FCL's firstOverSecond, and Box2D's b2CollidePolygons.
/// </remarks>
public sealed class CompoundShape
{
    // The root occupies index zero, and siblings occupy consecutive indices.
    // Leaf nodes store zero surface area to prevent further subdivision.
    private readonly (
        Aabb3d BoundingBox,
        double SurfaceArea,
        int FirstChildIndex,
        int PrismIndex)[] _nodes;

    // Maximum number of edges from the root to a leaf.
    private readonly int _height;

    /// <summary>Gets the prisms in their original order.</summary>
    public ImmutableArray<ConvexPrism3d> Prisms { get; }

    /// <summary>Gets the nodes' bounding boxes, starting with the root.</summary>
    public ImmutableArray<Aabb3d> BoundingBoxes
        => [.. _nodes.Select(node => node.BoundingBox)];

    /// <summary>
    /// Initializes a new instance of the <see cref="CompoundShape"/> class.
    /// </summary>
    /// <remarks>
    /// Builds the hierarchy from the bottom up by merging mutual nearest
    /// neighbors. The nearest neighbor minimizes the surface area of the
    /// combined bounding box.
    /// Based on Bullet's optimizeBottomUp and Walter et al.,
    /// "Fast Agglomerative Clustering for Rendering" (2008).
    /// </remarks>
    public CompoundShape(ImmutableArray<ConvexPrism3d> prisms)
    {
        Prisms = prisms;
        _nodes = new (Aabb3d, double, int, int)[
            Math.Max(2 * prisms.Length - 1, 0)];
        if (prisms.IsEmpty)
            return;

        // Track the remaining subtree roots and their heights.
        List<((Aabb3d BoundingBox, double, int, int) Node, int Height)> roots
            = [.. prisms.Select((prism, prismIndex)
                => ((prism.ComputeAabb(), 0d, -1, prismIndex), 0))];
        var firstChildIndex = _nodes.Length;
        var rootIndex = 0;
        var nearestIndex = FindNearest(rootIndex);
        while (roots.Count > 1)
        {
            // Merge two roots only when each is the other's nearest neighbor.
            var nextIndex = FindNearest(nearestIndex);
            if (nextIndex != rootIndex)
            {
                (rootIndex, nearestIndex) = (nearestIndex, nextIndex);
                continue;
            }

            var (node, height) = roots[rootIndex];
            var (nearestNode, nearestHeight) = roots[nearestIndex];
            firstChildIndex -= 2;
            _nodes[firstChildIndex] = node;
            _nodes[firstChildIndex + 1] = nearestNode;
            var boundingBox = node.BoundingBox.Union(nearestNode.BoundingBox);
            roots[rootIndex] = (
                (boundingBox, boundingBox.ComputeSurfaceArea(), firstChildIndex, -1),
                1 + Math.Max(height, nearestHeight));
            roots[nearestIndex] = roots[^1];
            roots.RemoveAt(roots.Count - 1);
            rootIndex = Math.Min(rootIndex, roots.Count - 1);
            nearestIndex = FindNearest(rootIndex);
        }
        (_nodes[0], _height) = roots[0];

        // Finds the root that minimizes the combined bounding box's surface area.
        int FindNearest(int rootIndex)
        {
            var boundingBox = roots[rootIndex].Node.BoundingBox;
            var leastSurfaceArea = double.PositiveInfinity;
            var nearestIndex = -1;
            for (var otherIndex = 0; otherIndex < roots.Count; otherIndex++)
            {
                if (otherIndex == rootIndex)
                    continue;

                var surfaceArea = boundingBox
                    .Union(roots[otherIndex].Node.BoundingBox)
                    .ComputeSurfaceArea();
                if (surfaceArea < leastSurfaceArea)
                    (leastSurfaceArea, nearestIndex) = (surfaceArea, otherIndex);
            }
            return nearestIndex;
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
    /// Finds the intersecting prisms in both shapes.
    /// </summary>
    /// <param name="pose">The pose of this shape.</param>
    /// <param name="other">The shape to test against.</param>
    /// <param name="otherPose">The pose of the other shape.</param>
    /// <param name="ignoredPrismIndices">
    /// The prism indices of this shape that may touch those in
    /// <paramref name="ignoredOtherPrismIndices"/>, if any.
    /// </param>
    /// <param name="ignoredOtherPrismIndices">
    /// The prism indices of the other shape that may touch those in
    /// <paramref name="ignoredPrismIndices"/>, if any.
    /// </param>
    /// <returns>
    /// A bit per prism of each shape, set for those that intersect, or
    /// <see langword="null"/> if none do.
    /// </returns>
    /// <remarks>Touching counts as intersection.</remarks>
    public (BitArray PrismIndices, BitArray OtherPrismIndices)? FindIntersections(
        Pose2d pose,
        CompoundShape other,
        Pose2d otherPose,
        IReadOnlySet<int>? ignoredPrismIndices = null,
        IReadOnlySet<int>? ignoredOtherPrismIndices = null)
    {
        if (Prisms.IsEmpty || other.Prisms.IsEmpty)
            return null;

        (BitArray PrismIndices, BitArray OtherPrismIndices)? intersections = null;
        var relativePose = pose.InverseTransformPose(otherPose);

        // Each split adds one pending pair and descends one level in either tree.
        Span<(int NodeIndex, int OtherNodeIndex)> stack
            = stackalloc (int, int)[_height + other._height + 1];
        var stackCount = 0;
        stack[stackCount++] = (0, 0);
        while (stackCount > 0)
        {
            var (nodeIndex, otherNodeIndex) = stack[--stackCount];
            ref readonly var node = ref _nodes[nodeIndex];
            ref readonly var otherNode = ref other._nodes[otherNodeIndex];
            if (!node.BoundingBox.Intersects(
                in otherNode.BoundingBox,
                in relativePose))
                continue;

            var firstChildIndex = node.FirstChildIndex;
            var otherFirstChildIndex = otherNode.FirstChildIndex;
            if (firstChildIndex < 0 && otherFirstChildIndex < 0)
            {
                var prismIndex = node.PrismIndex;
                var otherPrismIndex = otherNode.PrismIndex;
                // Skip pairs where both prisms are already marked as intersecting.
                if (!(intersections is { } found
                        && found.PrismIndices[prismIndex]
                        && found.OtherPrismIndices[otherPrismIndex])
                    && !(ignoredOtherPrismIndices?.Contains(otherPrismIndex) == true
                        && ignoredPrismIndices?.Contains(prismIndex) == true)
                    && Prisms[prismIndex].Footprint.Intersects(
                        other.Prisms[otherPrismIndex].Footprint,
                        relativePose))
                {
                    var (prismIndices, otherPrismIndices) = intersections
                        ??= (new(Prisms.Length), new(other.Prisms.Length));
                    prismIndices[prismIndex] = true;
                    otherPrismIndices[otherPrismIndex] = true;
                }
                continue;
            }

            // Descend into the node with the larger bounding box surface area.
            if (node.SurfaceArea >= otherNode.SurfaceArea)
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
        return intersections;
    }
}
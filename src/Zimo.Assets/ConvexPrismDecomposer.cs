using System.Collections.Immutable;
using System.Runtime.InteropServices;
using Zimo.Assets.Voxels;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets;

using CellSpan = (Point2i Cell, HeightFieldSpan Span);

/// <summary>
/// Provides convex prism decomposition of triangle meshes.
/// </summary>
/// <remarks>
/// Splits the voxelized mesh using guillotine cuts that minimize empty volume
/// in the resulting bounding boxes. Merges adjacent prisms in order of
/// increasing added volume, within tolerance. Footprints have at most
/// <see cref="ConvexPolygon2d.MaxVertexCount"/> vertices. Based on V-HACD's
/// splitting and HACD's and CoACD's merging.
/// </remarks>
public sealed class ConvexPrismDecomposer
{
    /// <summary>
    /// Initializes a new instance of the <see cref="ConvexPrismDecomposer"/> class.
    /// </summary>
    /// <param name="cellSize">The voxel edge length, in meters.</param>
    /// <param name="tolerance">
    /// Maximum distance, in meters, from a covered cell center to the nearest
    /// solid cell center.
    /// </param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="cellSize"/> is not positive, or
    /// <paramref name="tolerance"/> is negative.
    /// </exception>
    public ConvexPrismDecomposer(double cellSize, double tolerance)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(cellSize);
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);
        CellSize = cellSize;
        Tolerance = tolerance;
    }

    /// <summary>Gets the voxel edge length, in meters.</summary>
    public double CellSize { get; }

    /// <summary>
    /// Gets the maximum distance, in meters, from a covered cell center to the
    /// nearest solid cell center.
    /// </summary>
    public double Tolerance { get; }

    /// <summary>
    /// Decomposes a triangle mesh into convex prisms in the scene frame.
    /// </summary>
    /// <param name="mesh">The mesh, in the scene frame.</param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="mesh"/> has no vertices.
    /// </exception>
    public ImmutableArray<ConvexPrism3d> Decompose(TriangleMesh mesh)
    {
        var solid = HeightField.CreateFromMesh(mesh, CellSize);
        var region = solid.Dilate(Tolerance / CellSize);
        return Merge(solid, region, Split(solid));

        // Recursively splits boxes until each convex prism covers only solid
        // cell centers.
        static List<(VoxelBounds Bounds, VoxelPrism Prism)> Split(HeightField solid)
        {
            var grid = solid.Grid;
            var bins = new SplitBins(grid);

            // Stores clipped spans for pending boxes in contiguous ranges. 
            // The top box owns the last range.
            var pendingSpans = new CellSpan[solid.Spans.Length];
            var pendingSpanCount = 0;
            for (var cellY = 0; cellY < grid.CellCountY; cellY++)
                for (var cellX = 0; cellX < grid.CellCountX; cellX++)
                    foreach (var span in solid.GetSpans(
                        grid.GetCellIndex(cellX, cellY)))
                        pendingSpans[pendingSpanCount++] = (new(cellX, cellY), span);

            List<(VoxelBounds Bounds, VoxelPrism Prism)> splitLeaves = [];
            Stack<(VoxelBounds Bounds, int SpanStart)> pendingBounds = new();
            pendingBounds.Push((
                new(0, grid.CellCountX, 0, grid.CellCountY, 0, grid.LayerCount),
                0));
            while (pendingBounds.TryPop(out var pending))
            {
                var (bounds, spanStart) = pending;
                var spanEnd = pendingSpanCount;
                if (spanStart == spanEnd)
                    continue;

                var occupiedBounds = bins.FillBins(
                    pendingSpans.AsSpan(spanStart..spanEnd),
                    bounds);
                var footprint = ConvexPolygon2d.ComputeEnclosingVertices(
                    bins.GetOutlineCorners(occupiedBounds));
                if (solid.ContainsPrism(
                    footprint,
                    occupiedBounds.LayerStart,
                    occupiedBounds.LayerEnd))
                {
                    splitLeaves.Add((
                        occupiedBounds,
                        VoxelPrism.Create(
                            grid,
                            footprint,
                            occupiedBounds.LayerStart,
                            occupiedBounds.LayerEnd)));
                    pendingSpanCount = spanStart;
                    continue;
                }

                var (splitAxis, splitIndex) = bins.FindBestSplit(occupiedBounds);
                var (lowerBounds, upperBounds)
                    = occupiedBounds.Split(splitAxis, splitIndex);

                // Partitions spans at the split plane in one pass, writing upper spans
                // in place and appending lower spans before compacting them.
                // Spans are already clipped to the parent bounds.
                if (pendingSpans.Length < 2 * spanEnd - spanStart)
                    Array.Resize(ref pendingSpans, 2 * (2 * spanEnd - spanStart));
                var upperSpanEnd = spanStart;
                var lowerSpanEnd = spanEnd;
                for (var spanIndex = spanStart; spanIndex < spanEnd; spanIndex++)
                {
                    var (cell, span) = pendingSpans[spanIndex];
                    var (lowerSpan, upperSpan) = (span, span);
                    if (splitAxis == Axis3d.Z)
                    {
                        lowerSpan = span.Intersect(span.LayerStart, splitIndex);
                        upperSpan = span.Intersect(splitIndex, span.LayerEnd);
                    }
                    else if ((splitAxis == Axis3d.X ? cell.X : cell.Y) < splitIndex)
                        upperSpan = default;
                    else
                        lowerSpan = default;

                    if (!lowerSpan.IsEmpty)
                        pendingSpans[lowerSpanEnd++] = (cell, lowerSpan);
                    if (!upperSpan.IsEmpty)
                        pendingSpans[upperSpanEnd++] = (cell, upperSpan);
                }
                pendingSpans.AsSpan(spanEnd..lowerSpanEnd)
                    .CopyTo(pendingSpans.AsSpan(upperSpanEnd));
                pendingSpanCount = upperSpanEnd + lowerSpanEnd - spanEnd;
                pendingBounds.Push((upperBounds, spanStart));
                pendingBounds.Push((lowerBounds, upperSpanEnd));
            }
            return splitLeaves;
        }

        // Merges adjacent prisms in order of increasing added volume,
        // keeping covered cell centers within the tolerance region.
        static ImmutableArray<ConvexPrism3d> Merge(
            HeightField solid,
            HeightField region,
            List<(VoxelBounds Bounds, VoxelPrism Prism)> splitLeaves)
        {
            var grid = solid.Grid;
            List<VoxelPrism> voxelPrisms
                = [.. splitLeaves.Select(leaf => leaf.Prism)];
            List<HashSet<int>> neighborIndicesByPrism
                = [.. splitLeaves.Select(_ => new HashSet<int>())];
            AddFaceNeighbors(splitLeaves, neighborIndicesByPrism);

            // Queues indices instead of prisms to reduce heap movement.
            List<(int FirstPrismIndex, int SecondPrismIndex, VoxelPrism Merged)>
                candidateMerges = [];
            PriorityQueue<int, (long, int, int)> mergeQueue = new();
            for (
                var firstPrismIndex = 0;
                firstPrismIndex < voxelPrisms.Count;
                firstPrismIndex++)
                foreach (var secondPrismIndex
                    in neighborIndicesByPrism[firstPrismIndex])
                    if (firstPrismIndex < secondPrismIndex)
                        EnqueueMerge(firstPrismIndex, secondPrismIndex);

            HashSet<int> replacedPrismIndices = [];
            while (mergeQueue.TryDequeue(out var candidateMergeIndex, out _))
            {
                // Defers coverage checks until dequeue 
                // because most queued merges become stale.
                var (firstPrismIndex, secondPrismIndex, mergedPrism)
                    = candidateMerges[candidateMergeIndex];
                if (replacedPrismIndices.Contains(firstPrismIndex)
                    || replacedPrismIndices.Contains(secondPrismIndex)
                    || !region.ContainsPrism(
                        mergedPrism.Footprint,
                        mergedPrism.LayerStart,
                        mergedPrism.LayerEnd))
                    continue;

                replacedPrismIndices.Add(firstPrismIndex);
                replacedPrismIndices.Add(secondPrismIndex);
                var mergedPrismIndex = voxelPrisms.Count;
                voxelPrisms.Add(mergedPrism);
                HashSet<int> mergedNeighborIndices =
                [
                    .. neighborIndicesByPrism[firstPrismIndex],
                    .. neighborIndicesByPrism[secondPrismIndex]
                ];
                mergedNeighborIndices.Remove(firstPrismIndex);
                mergedNeighborIndices.Remove(secondPrismIndex);
                neighborIndicesByPrism.Add(mergedNeighborIndices);
                foreach (var neighborIndex in mergedNeighborIndices)
                {
                    neighborIndicesByPrism[neighborIndex].Remove(firstPrismIndex);
                    neighborIndicesByPrism[neighborIndex].Remove(secondPrismIndex);
                    neighborIndicesByPrism[neighborIndex].Add(mergedPrismIndex);
                    EnqueueMerge(neighborIndex, mergedPrismIndex);
                }
            }

            var prisms = ImmutableArray.CreateBuilder<ConvexPrism3d>();
            for (var prismIndex = 0; prismIndex < voxelPrisms.Count; prismIndex++)
                if (!replacedPrismIndices.Contains(prismIndex))
                    prisms.Add(voxelPrisms[prismIndex].ToConvexPrism3d(grid));
            return prisms.ToImmutable();

            // Prioritizes added volume, then prism indices for deterministic
            // tie-breaking.
            void EnqueueMerge(int firstPrismIndex, int secondPrismIndex)
            {
                var first = voxelPrisms[firstPrismIndex];
                var second = voxelPrisms[secondPrismIndex];
                var mergedPrism = first.MergeWith(second, grid);
                mergeQueue.Enqueue(
                    candidateMerges.Count,
                    (
                        mergedPrism.Volume - first.Volume - second.Volume,
                        firstPrismIndex,
                        secondPrismIndex));
                candidateMerges.Add(
                    (firstPrismIndex, secondPrismIndex, mergedPrism));
            }

            // Registers face-adjacent boxes using sweep and prune: sweep along 
            // one face axis and test overlap along the other.
            static void AddFaceNeighbors(
                List<(VoxelBounds Bounds, VoxelPrism Prism)> splitLeaves,
                List<HashSet<int>> neighborIndicesByPrism)
            {
                var leafRanges = new (int Start, int End)[3 * splitLeaves.Count];
                for (var leafIndex = 0; leafIndex < splitLeaves.Count; leafIndex++)
                    for (var axis = Axis3d.X; axis <= Axis3d.Z; axis++)
                        leafRanges[3 * leafIndex + (int)axis]
                            = splitLeaves[leafIndex].Bounds[axis];

                // Axes normal to the face, along the sweep, and perpendicular to both.
                ReadOnlySpan<(Axis3d Plane, Axis3d Sweep, Axis3d Third)> axes =
                [
                    (Axis3d.X, Axis3d.Y, Axis3d.Z),
                    (Axis3d.Y, Axis3d.Z, Axis3d.X),
                    (Axis3d.Z, Axis3d.X, Axis3d.Y)
                ];
                List<(int Plane, int SweepStart, bool IsStart, int LeafIndex)> faces
                    = [];
                List<int> endingLeafIndices = [];
                List<int> startingLeafIndices = [];
                foreach (var (planeAxis, sweepAxis, thirdAxis) in axes)
                {
                    faces.Clear();
                    for (
                        var leafIndex = 0;
                        leafIndex < splitLeaves.Count;
                        leafIndex++)
                    {
                        var (start, end)
                            = leafRanges[3 * leafIndex + (int)planeAxis];
                        var sweepStart
                            = leafRanges[3 * leafIndex + (int)sweepAxis].Start;
                        faces.Add((end, sweepStart, false, leafIndex));
                        faces.Add((start, sweepStart, true, leafIndex));
                    }
                    faces.Sort();

                    for (var faceIndex = 0; faceIndex < faces.Count; faceIndex++)
                    {
                        var (plane, sweepStart, isStart, leafIndex)
                            = faces[faceIndex];
                        if (faceIndex == 0 || faces[faceIndex - 1].Plane != plane)
                        {
                            endingLeafIndices.Clear();
                            startingLeafIndices.Clear();
                        }

                        // Removes boxes passed by the sweep and tests remaining
                        // candidates on the third axis.
                        var thirdAxisRange
                            = leafRanges[3 * leafIndex + (int)thirdAxis];
                        var acrossLeafIndices
                            = isStart ? endingLeafIndices : startingLeafIndices;
                        var keptCount = 0;
                        foreach (var acrossLeafIndex
                            in CollectionsMarshal.AsSpan(acrossLeafIndices))
                        {
                            if (leafRanges[3 * acrossLeafIndex + (int)sweepAxis].End
                                <= sweepStart)
                                continue;

                            acrossLeafIndices[keptCount++] = acrossLeafIndex;
                            var acrossThirdAxisRange
                                = leafRanges[3 * acrossLeafIndex + (int)thirdAxis];
                            if (acrossThirdAxisRange.Start < thirdAxisRange.End
                                && thirdAxisRange.Start < acrossThirdAxisRange.End)
                            {
                                neighborIndicesByPrism[leafIndex]
                                    .Add(acrossLeafIndex);
                                neighborIndicesByPrism[acrossLeafIndex]
                                    .Add(leafIndex);
                            }
                        }
                        CollectionsMarshal.SetCount(acrossLeafIndices, keptCount);
                        (isStart ? startingLeafIndices : endingLeafIndices)
                            .Add(leafIndex);
                    }
                }
            }
        }
    }
}

// Represents voxel bounds with inclusive starts and exclusive ends. Layers run along Z.
file readonly record struct VoxelBounds(
    int CellXStart,
    int CellXEnd,
    int CellYStart,
    int CellYEnd,
    int LayerStart,
    int LayerEnd)
{
    public (int Start, int End) this[Axis3d axis]
        => axis switch
        {
            Axis3d.X => (CellXStart, CellXEnd),
            Axis3d.Y => (CellYStart, CellYEnd),
            _ => (LayerStart, LayerEnd)
        };

    public (VoxelBounds Lower, VoxelBounds Upper) Split(Axis3d axis, int splitIndex)
        => axis switch
        {
            Axis3d.X => (this with { CellXEnd = splitIndex },
                this with { CellXStart = splitIndex }),
            Axis3d.Y => (this with { CellYEnd = splitIndex },
                this with { CellYStart = splitIndex }),
            _ => (this with { LayerEnd = splitIndex },
                this with { LayerStart = splitIndex })
        };
}

// Represents a convex prism in index space.
// Volume is the number of covered voxel centers.
file readonly record struct VoxelPrism(
    Point2d[] Footprint,
    int LayerStart,
    int LayerEnd,
    long Volume)
{
    public static VoxelPrism Create(
        VoxelGrid grid,
        Point2d[] footprint,
        int layerStart,
        int layerEnd)
        => new(
            footprint,
            layerStart,
            layerEnd,
            (long)grid.CountCellsInside(footprint) * (layerEnd - layerStart));

    // Encloses both footprints and layer ranges.
    public VoxelPrism MergeWith(VoxelPrism other, VoxelGrid grid)
    {
        Span<Point2d> points
            = stackalloc Point2d[Footprint.Length + other.Footprint.Length];
        Footprint.CopyTo(points);
        other.Footprint.CopyTo(points[Footprint.Length..]);
        return Create(
            grid,
            ConvexPolygon2d.ComputeEnclosingVertices(points),
            Math.Min(LayerStart, other.LayerStart),
            Math.Max(LayerEnd, other.LayerEnd));
    }

    public ConvexPrism3d ToConvexPrism3d(VoxelGrid grid)
    {
        Span<Point2d> vertices = stackalloc Point2d[Footprint.Length];
        for (var vertexIndex = 0; vertexIndex < Footprint.Length; vertexIndex++)
            vertices[vertexIndex] = grid.IndexToWorld(Footprint[vertexIndex]);
        return new(
            new(vertices),
            grid.GetLayerBottomHeight(LayerStart),
            grid.GetLayerBottomHeight(LayerEnd));
    }
}

// Stores per-axis occupancy bins for split evaluation. Separate start and end bins let
// each span update only two layer bins rather than every covered layer.
file sealed class SplitBins
{
    private readonly Bin[] _cellXBins;
    private readonly Bin[] _cellYBins;
    private readonly Bin[] _bottomLayerBins;
    private readonly Bin[] _topLayerBins;
    private readonly Bin[][] _lowerBins;
    private readonly Bin[][] _upperBins;
    private readonly double[] _lowerExcess;
    private readonly double[] _upperExcess;
    private readonly List<Point2d> _outlineCorners = [];

    public SplitBins(VoxelGrid grid)
    {
        _cellXBins = new Bin[grid.CellCountX];
        _cellYBins = new Bin[grid.CellCountY];
        _bottomLayerBins = new Bin[grid.LayerCount];
        _topLayerBins = new Bin[grid.LayerCount];
        // Bins for the lower and upper split halves, indexed by axis.
        _lowerBins = [_cellXBins, _cellYBins, _bottomLayerBins];
        _upperBins = [_cellXBins, _cellYBins, _topLayerBins];
        var longestAxisCount = Math.Max(
            grid.LayerCount,
            Math.Max(grid.CellCountX, grid.CellCountY));
        _lowerExcess = new double[longestAxisCount];
        _upperExcess = new double[longestAxisCount];
    }

    // Bins spans and returns their occupied bounds.
    public VoxelBounds FillBins(ReadOnlySpan<CellSpan> spans, VoxelBounds bounds)
    {
        _cellXBins.AsSpan(bounds.CellXStart..bounds.CellXEnd).Fill(Bin.Empty);
        _cellYBins.AsSpan(bounds.CellYStart..bounds.CellYEnd).Fill(Bin.Empty);
        _bottomLayerBins.AsSpan(bounds.LayerStart..bounds.LayerEnd)
            .Fill(Bin.Empty);
        _topLayerBins.AsSpan(bounds.LayerStart..bounds.LayerEnd)
            .Fill(Bin.Empty);

        foreach (var ((cellX, cellY), (spanLayerStart, spanLayerEnd)) in spans)
        {
            var voxelCount = spanLayerEnd - spanLayerStart;
            _cellXBins[cellX]
                .Add(voxelCount, cellY, spanLayerStart, spanLayerEnd - 1);
            _cellYBins[cellY]
                .Add(voxelCount, cellX, spanLayerStart, spanLayerEnd - 1);
            // Counts span starts and ends for the layer occupancy sweep.
            _bottomLayerBins[spanLayerStart].Add(1, cellX, cellY, cellY);
            _topLayerBins[spanLayerEnd - 1].Add(1, cellX, cellY, cellY);
        }

        // Counts active spans by subtracting ended spans from started spans.
        var layerVoxelCount = 0L;
        for (
            var layerIndex = bounds.LayerStart;
            layerIndex < bounds.LayerEnd;
            layerIndex++)
        {
            var endingVoxelCount = _topLayerBins[layerIndex].VoxelCount;
            layerVoxelCount += _bottomLayerBins[layerIndex].VoxelCount;
            _bottomLayerBins[layerIndex].VoxelCount = layerVoxelCount;
            _topLayerBins[layerIndex].VoxelCount = layerVoxelCount;
            layerVoxelCount -= endingVoxelCount;
        }

        var (cellXStart, cellXEnd)
            = FindOccupiedRange(_cellXBins, bounds.CellXStart, bounds.CellXEnd);
        var (cellYStart, cellYEnd)
            = FindOccupiedRange(_cellYBins, bounds.CellYStart, bounds.CellYEnd);
        var (layerStart, layerEnd) = FindOccupiedRange(
            _bottomLayerBins,
            bounds.LayerStart,
            bounds.LayerEnd);
        return new(cellXStart, cellXEnd, cellYStart, cellYEnd, layerStart, layerEnd);

        static (int Start, int End) FindOccupiedRange(
            ReadOnlySpan<Bin> bins,
            int binStart,
            int binEnd)
        {
            while (bins[binStart].VoxelCount == 0)
                binStart++;
            while (bins[binEnd - 1].VoxelCount == 0)
                binEnd--;
            return (binStart, binEnd);
        }
    }

    // Returns ordered extreme occupied cell corners at each X,
    // the only candidates for the hull.
    public ReadOnlySpan<Point2d> GetOutlineCorners(VoxelBounds bounds)
    {
        _outlineCorners.Clear();
        for (var x = bounds.CellXStart; x <= bounds.CellXEnd; x++)
        {
            var (lowestY, highestY) = (int.MaxValue, int.MinValue);
            // Checks cells on both sides of the grid line.
            for (var cellX = x - 1; cellX <= x; cellX++)
            {
                if (cellX < bounds.CellXStart
                    || cellX >= bounds.CellXEnd
                    || _cellXBins[cellX].VoxelCount == 0)
                    continue;

                lowestY = Math.Min(lowestY, _cellXBins[cellX].MinFirstIndex);
                highestY = Math.Max(highestY, _cellXBins[cellX].MaxFirstIndex + 1);
            }
            if (lowestY > highestY)
                continue;

            _outlineCorners.Add(new(x, lowestY));
            _outlineCorners.Add(new(x, highestY));
        }
        return CollectionsMarshal.AsSpan(_outlineCorners);
    }

    // Finds the axis-aligned split minimizing empty volume in both bounding boxes.
    // Ties favor layers, then Y, then X.
    public (Axis3d Axis, int SplitIndex) FindBestSplit(VoxelBounds bounds)
    {
        var leastExcess = double.MaxValue;
        var bestAxis = Axis3d.Z;
        var bestSplitIndex = 0;
        ReadOnlySpan<Axis3d> axes = [Axis3d.Z, Axis3d.Y, Axis3d.X];
        foreach (var axis in axes)
        {
            var (start, end) = bounds[axis];
            if (end - start < 2)
                continue;

            ComputeExcess(
                _lowerBins[(int)axis].AsSpan(start..end),
                _lowerExcess,
                isReversed: false);
            ComputeExcess(
                _upperBins[(int)axis].AsSpan(start..end),
                _upperExcess,
                isReversed: true);
            for (var splitOffset = 1; splitOffset < end - start; splitOffset++)
            {
                var excess
                    = _lowerExcess[splitOffset - 1] + _upperExcess[splitOffset];
                if (excess < leastExcess)
                    (leastExcess, bestAxis, bestSplitIndex)
                        = (excess, axis, start + splitOffset);
            }
        }
        return (bestAxis, bestSplitIndex);

        // Counts the empty voxels in the bounding box of each prefix or suffix
        // of bins.
        static void ComputeExcess(
            ReadOnlySpan<Bin> bins,
            Span<double> excess,
            bool isReversed)
        {
            var minBinIndex = int.MaxValue;
            var maxBinIndex = int.MinValue;
            var minFirstIndex = int.MaxValue;
            var maxFirstIndex = int.MinValue;
            var minSecondIndex = int.MaxValue;
            var maxSecondIndex = int.MinValue;
            var voxelCount = 0L;
            for (var stepIndex = 0; stepIndex < bins.Length; stepIndex++)
            {
                var binIndex = isReversed ? bins.Length - 1 - stepIndex : stepIndex;
                var bin = bins[binIndex];
                if (bin.VoxelCount > 0)
                {
                    minBinIndex = Math.Min(minBinIndex, binIndex);
                    maxBinIndex = Math.Max(maxBinIndex, binIndex);
                    minFirstIndex = Math.Min(minFirstIndex, bin.MinFirstIndex);
                    maxFirstIndex = Math.Max(maxFirstIndex, bin.MaxFirstIndex);
                    minSecondIndex = Math.Min(minSecondIndex, bin.MinSecondIndex);
                    maxSecondIndex = Math.Max(maxSecondIndex, bin.MaxSecondIndex);
                    voxelCount += bin.VoxelCount;
                }
                excess[binIndex] = voxelCount == 0
                    ? 0
                    : (maxBinIndex - minBinIndex + 1.0)
                        * (maxFirstIndex - minFirstIndex + 1)
                        * (maxSecondIndex - minSecondIndex + 1)
                        - voxelCount;
            }
        }
    }

    // Stores a slice's voxel count and the index bounds of its spans on the
    // other two axes, First then Second in X, Y, Z order, maxima inclusive.
    // Layer bins bound only the spans that start or end in their layer.
    private record struct Bin(
        long VoxelCount,
        int MinFirstIndex,
        int MaxFirstIndex,
        int MinSecondIndex,
        int MaxSecondIndex)
    {
        public static Bin Empty
            => new(0, int.MaxValue, int.MinValue, int.MaxValue, int.MinValue);

        public void Add(
            int voxelCount,
            int firstIndex,
            int minSecondIndex,
            int maxSecondIndex)
        {
            VoxelCount += voxelCount;
            MinFirstIndex = Math.Min(MinFirstIndex, firstIndex);
            MaxFirstIndex = Math.Max(MaxFirstIndex, firstIndex);
            MinSecondIndex = Math.Min(MinSecondIndex, minSecondIndex);
            MaxSecondIndex = Math.Max(MaxSecondIndex, maxSecondIndex);
        }
    }
}
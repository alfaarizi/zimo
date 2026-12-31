using System.Collections.Immutable;
using System.Runtime.InteropServices;
using Zimo.Assets.Voxels;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets;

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
public static class ConvexPrismDecomposer
{
    /// <summary>
    /// Decomposes a triangle mesh into convex prisms in the scene frame.
    /// </summary>
    /// <param name="mesh">The mesh, in the scene frame.</param>
    /// <param name="cellSize">The voxel edge length, in meters.</param>
    /// <param name="tolerance">
    /// Maximum distance, in meters, from a covered cell center to the nearest
    /// solid cell center.
    /// </param>
    /// <param name="minHeight">
    /// The height, in meters, below which surfaces are left out.
    /// </param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="mesh"/> has no vertices, <paramref name="cellSize"/> is
    /// not positive, or <paramref name="tolerance"/> is negative.
    /// </exception>
    public static ImmutableArray<ConvexPrism3d> Decompose(
        TriangleMesh mesh,
        double cellSize,
        double tolerance,
        double minHeight = double.NegativeInfinity)
    {
        ArgumentOutOfRangeException.ThrowIfZero(
            mesh.Vertices.Length,
            nameof(mesh));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(cellSize);
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);
        var solid = HeightField.CreateFromMesh(mesh, cellSize, minHeight);
        var dilatedSolid = solid.Dilate(tolerance / cellSize);
        return Merge(solid, dilatedSolid, Split(solid));

        // Splits the occupied bounds until each prism covers only
        // solid voxel centers.
        static List<VoxelPrism> Split(HeightField solid)
        {
            var grid = solid.Grid;
            var bins = new SplitBins(grid);

            // Each pending region occupies a contiguous range of solid boxes.
            // The region at the top of the stack occupies the last range.
            var solidBoxes = new VoxelBounds[solid.SpanCount];
            var solidBoxCount = 0;
            for (var columnIndex = 0; columnIndex < grid.ColumnCount; columnIndex++)
                foreach (var span in solid.GetSpans(columnIndex))
                {
                    // Combine identical spans along X, then extend matching runs
                    // along Y.
                    var cellCountX = solid.CountColumnsAlongX(columnIndex, span);
                    if (cellCountX == 0
                        || solid.CountColumnsAlongX(
                            columnIndex - grid.CellCountX,
                            span) == cellCountX)
                        continue;

                    var cellCountY = 1;
                    while (solid.CountColumnsAlongX(
                        columnIndex + cellCountY * grid.CellCountX,
                        span) == cellCountX)
                        cellCountY++;
                    var (cellX, cellY) = grid.GetColumn(columnIndex);
                    solidBoxes[solidBoxCount++] = new(
                        cellX,
                        cellX + cellCountX,
                        cellY,
                        cellY + cellCountY,
                        span.CellZStart,
                        span.CellZEnd);
                }

            List<VoxelPrism> splitLeaves = [];
            Stack<(VoxelBounds Bounds, int FirstBoxIndex)> pendingBounds = new();
            pendingBounds.Push((
                new(0, grid.CellCountX, 0, grid.CellCountY, 0, grid.CellCountZ),
                0));
            while (pendingBounds.TryPop(out var pending))
            {
                var (bounds, firstBoxIndex) = pending;
                var endBoxIndex = solidBoxCount;
                if (firstBoxIndex == endBoxIndex)
                    continue;

                var occupiedBounds = bins.FillBins(
                    solidBoxes.AsSpan(firstBoxIndex..endBoxIndex),
                    bounds);
                var footprint = ConvexPolygon2d.ComputeEnclosingVertices(
                    bins.GetOutlineCorners(occupiedBounds));
                HeightFieldSpan cellZRange
                    = new(occupiedBounds.CellZStart, occupiedBounds.CellZEnd);
                if (solid.ContainsPrism(footprint, cellZRange))
                {
                    splitLeaves.Add(
                        VoxelPrism.Create(grid, footprint, occupiedBounds));
                    solidBoxCount = firstBoxIndex;
                    continue;
                }

                var (splitAxis, splitIndex) = bins.FindBestSplit(occupiedBounds);
                var (lowerBounds, upperBounds)
                    = occupiedBounds.Split(splitAxis, splitIndex);

                // Partition the boxes in one pass. Write upper boxes in place,
                // append lower boxes, then move them directly after the upper boxes.
                if (solidBoxes.Length < 2 * endBoxIndex - firstBoxIndex)
                    Array.Resize(
                        ref solidBoxes,
                        2 * (2 * endBoxIndex - firstBoxIndex));
                var endUpperBoxIndex = firstBoxIndex;
                var endLowerBoxIndex = endBoxIndex;
                for (
                    var boxIndex = firstBoxIndex;
                    boxIndex < endBoxIndex;
                    boxIndex++)
                {
                    var box = solidBoxes[boxIndex];
                    var (start, end) = box[splitAxis];
                    var (lowerBox, upperBox) = start < splitIndex && splitIndex < end
                        ? box.Split(splitAxis, splitIndex)
                        : (box, box);
                    if (start < splitIndex)
                        solidBoxes[endLowerBoxIndex++] = lowerBox;
                    if (end > splitIndex)
                        solidBoxes[endUpperBoxIndex++] = upperBox;
                }
                solidBoxes.AsSpan(endBoxIndex..endLowerBoxIndex)
                    .CopyTo(solidBoxes.AsSpan(endUpperBoxIndex));
                solidBoxCount = endUpperBoxIndex + endLowerBoxIndex - endBoxIndex;
                pendingBounds.Push((upperBounds, firstBoxIndex));
                pendingBounds.Push((lowerBounds, endUpperBoxIndex));
            }
            return splitLeaves;
        }

        // Merges adjacent prisms in order of increasing added volume,
        // keeping covered cell centers within the dilated solid.
        static ImmutableArray<ConvexPrism3d> Merge(
            HeightField solid,
            HeightField dilatedSolid,
            List<VoxelPrism> splitLeaves)
        {
            var grid = solid.Grid;
            List<VoxelPrism> voxelPrisms = [.. splitLeaves];
            List<HashSet<int>> neighborIndicesByPrism
                = [.. splitLeaves.Select(_ => new HashSet<int>())];
            AddFaceNeighbors(splitLeaves, neighborIndicesByPrism);

            // Queue candidate indices to reduce data movement within the heap.
            List<(int FirstPrismIndex, int SecondPrismIndex, VoxelPrism? Merged)>
                candidateMerges = [];
            PriorityQueue<int, double> mergeQueue = new();
            for (
                var firstPrismIndex = 0;
                firstPrismIndex < voxelPrisms.Count;
                firstPrismIndex++)
                foreach (var secondPrismIndex
                    in neighborIndicesByPrism[firstPrismIndex])
                    if (firstPrismIndex < secondPrismIndex)
                        AddCandidateMerge(firstPrismIndex, secondPrismIndex);

            HashSet<int> replacedPrismIndices = [];
            while (mergeQueue.TryDequeue(out var candidateMergeIndex, out _))
            {
                var (firstPrismIndex, secondPrismIndex, mergedPrism)
                    = candidateMerges[candidateMergeIndex];
                if (replacedPrismIndices.Contains(firstPrismIndex)
                    || replacedPrismIndices.Contains(secondPrismIndex))
                    continue;

                // Defer the exact volume calculation until the candidate reaches the
                // front of the queue, then requeue it with its actual cost. Most
                // candidates become obsolete before reaching this point.
                if (mergedPrism is null)
                {
                    var first = voxelPrisms[firstPrismIndex];
                    var second = voxelPrisms[secondPrismIndex];
                    mergedPrism = first.MergeWith(second, grid);
                    candidateMerges[candidateMergeIndex]
                        = (firstPrismIndex, secondPrismIndex, mergedPrism);
                    EnqueueMerge(
                        candidateMergeIndex,
                        mergedPrism.Volume - first.Volume - second.Volume);
                    continue;
                }

                if (!dilatedSolid.ContainsPrism(
                    mergedPrism.Footprint,
                    mergedPrism.CellZRange))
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
                    AddCandidateMerge(neighborIndex, mergedPrismIndex);
                }
            }

            var prisms = ImmutableArray.CreateBuilder<ConvexPrism3d>();
            for (var prismIndex = 0; prismIndex < voxelPrisms.Count; prismIndex++)
                if (!replacedPrismIndices.Contains(prismIndex))
                    prisms.Add(voxelPrisms[prismIndex].ToConvexPrism3d(grid));
            return prisms.ToImmutable();

            void AddCandidateMerge(int firstPrismIndex, int secondPrismIndex)
            {
                EnqueueMerge(
                    candidateMerges.Count,
                    voxelPrisms[firstPrismIndex].EstimateAddedVolume(
                        voxelPrisms[secondPrismIndex]));
                candidateMerges.Add((firstPrismIndex, secondPrismIndex, null));
            }

            // Break ties in favor of earlier candidates using a fraction of a voxel.
            void EnqueueMerge(int candidateMergeIndex, long addedVolume)
                => mergeQueue.Enqueue(
                    candidateMergeIndex,
                    addedVolume + (double)candidateMergeIndex / int.MaxValue);

            // Finds boxes that share a face using sweep and prune. Sweeps along
            // one axis of each face and tests for overlap along the other.
            static void AddFaceNeighbors(
                List<VoxelPrism> splitLeaves,
                List<HashSet<int>> neighborIndicesByPrism)
            {
                var leafRanges = new (int Start, int End)[3 * splitLeaves.Count];
                for (var leafIndex = 0; leafIndex < splitLeaves.Count; leafIndex++)
                    for (var axis = Axis3d.X; axis <= Axis3d.Z; axis++)
                        leafRanges[3 * leafIndex + (int)axis]
                            = splitLeaves[leafIndex].Bounds[axis];

                // The face normal, sweep axis, and remaining axis, respectively.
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
                    // Use an explicit comparison to enable ahead-of-time
                    // compilation.
                    faces.Sort((a, b) => a.Plane != b.Plane
                        ? a.Plane.CompareTo(b.Plane)
                        : a.SweepStart.CompareTo(b.SweepStart));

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
                        var oppositeLeafIndices
                            = isStart ? endingLeafIndices : startingLeafIndices;
                        var keptCount = 0;
                        foreach (var oppositeLeafIndex
                            in CollectionsMarshal.AsSpan(oppositeLeafIndices))
                        {
                            if (leafRanges[3 * oppositeLeafIndex + (int)sweepAxis]
                                .End <= sweepStart)
                                continue;

                            oppositeLeafIndices[keptCount++] = oppositeLeafIndex;
                            var oppositeThirdAxisRange
                                = leafRanges[3 * oppositeLeafIndex + (int)thirdAxis];
                            if (oppositeThirdAxisRange.Start < thirdAxisRange.End
                                && thirdAxisRange.Start < oppositeThirdAxisRange.End)
                            {
                                neighborIndicesByPrism[leafIndex]
                                    .Add(oppositeLeafIndex);
                                neighborIndicesByPrism[oppositeLeafIndex]
                                    .Add(leafIndex);
                            }
                        }
                        CollectionsMarshal.SetCount(oppositeLeafIndices, keptCount);
                        (isStart ? startingLeafIndices : endingLeafIndices)
                            .Add(leafIndex);
                    }
                }
            }
        }
    }
}

// Represents voxel bounds with inclusive starts and exclusive ends.
file readonly record struct VoxelBounds(
    int CellXStart,
    int CellXEnd,
    int CellYStart,
    int CellYEnd,
    int CellZStart,
    int CellZEnd)
{
    public (int Start, int End) this[Axis3d axis]
        => axis switch
        {
            Axis3d.X => (CellXStart, CellXEnd),
            Axis3d.Y => (CellYStart, CellYEnd),
            _ => (CellZStart, CellZEnd)
        };

    // Returns the smallest bounding box enclosing both voxel ranges.
    public VoxelBounds Union(VoxelBounds other)
        => new(
            Math.Min(CellXStart, other.CellXStart),
            Math.Max(CellXEnd, other.CellXEnd),
            Math.Min(CellYStart, other.CellYStart),
            Math.Max(CellYEnd, other.CellYEnd),
            Math.Min(CellZStart, other.CellZStart),
            Math.Max(CellZEnd, other.CellZEnd));

    public (VoxelBounds Lower, VoxelBounds Upper) Split(Axis3d axis, int splitIndex)
        => axis switch
        {
            Axis3d.X => (this with { CellXEnd = splitIndex },
                this with { CellXStart = splitIndex }),
            Axis3d.Y => (this with { CellYEnd = splitIndex },
                this with { CellYStart = splitIndex }),
            _ => (this with { CellZEnd = splitIndex },
                this with { CellZStart = splitIndex })
        };
}

// Represents a convex prism in grid coordinates and the bounds of its
// source voxels. ColumnCount counts columns whose centers lie within
// the footprint.
file sealed record VoxelPrism(
    Point2d[] Footprint,
    VoxelBounds Bounds,
    int ColumnCount)
{
    // The vertical range of cells covered by the prism.
    public HeightFieldSpan CellZRange
        => new(Bounds.CellZStart, Bounds.CellZEnd);

    // Volume measured by the number of voxel centers inside the prism.
    public long Volume
        => (long)ColumnCount * (Bounds.CellZEnd - Bounds.CellZStart);

    public static VoxelPrism Create(
        VoxelGrid grid,
        Point2d[] footprint,
        VoxelBounds bounds)
        => new(footprint, bounds, grid.CountColumnsInside(footprint));

    // Encloses both footprints and Z ranges.
    public VoxelPrism MergeWith(VoxelPrism other, VoxelGrid grid)
    {
        Span<Point2d> points
            = stackalloc Point2d[Footprint.Length + other.Footprint.Length];
        Footprint.CopyTo(points);
        other.Footprint.CopyTo(points[Footprint.Length..]);
        return Create(
            grid,
            ConvexPolygon2d.ComputeEnclosingVertices(points),
            Bounds.Union(other.Bounds));
    }

    // Estimates the minimum added volume by using the overlap of the
    // bounding boxes as an upper bound on the footprint overlap.
    public long EstimateAddedVolume(VoxelPrism other)
    {
        var (bounds, otherBounds) = (Bounds, other.Bounds);
        var sharedCellCountX = Math.Min(bounds.CellXEnd, otherBounds.CellXEnd)
            - Math.Max(bounds.CellXStart, otherBounds.CellXStart);
        var sharedCellCountY = Math.Min(bounds.CellYEnd, otherBounds.CellYEnd)
            - Math.Max(bounds.CellYStart, otherBounds.CellYStart);
        var minColumnCount = Math.Max(
            Math.Max(ColumnCount, other.ColumnCount),
            ColumnCount + other.ColumnCount
                - Math.Max(sharedCellCountX, 0) * Math.Max(sharedCellCountY, 0));
        var (_, _, _, _, cellZStart, cellZEnd) = bounds.Union(otherBounds);
        return (long)minColumnCount * (cellZEnd - cellZStart)
            - Volume - other.Volume;
    }

    public ConvexPrism3d ToConvexPrism3d(VoxelGrid grid)
    {
        Span<Point2d> vertices = stackalloc Point2d[Footprint.Length];
        for (var vertexIndex = 0; vertexIndex < Footprint.Length; vertexIndex++)
            vertices[vertexIndex] = grid.IndexToWorld(Footprint[vertexIndex]);
        return new(
            new(vertices),
            grid.GetCellMinZ(CellZRange.CellZStart),
            grid.GetCellMinZ(CellZRange.CellZEnd));
    }
}

// Tracks voxel occupancy along each axis to evaluate candidate splits.
// Each box contributes only to its first and last bins along each axis.
file sealed class SplitBins
{
    private readonly Bin[][] _startBinsByAxis;
    private readonly Bin[][] _endBinsByAxis;
    private readonly double[] _lowerEmptyVolumes;
    private readonly double[] _upperEmptyVolumes;
    private readonly List<Point2d> _outlineCorners = [];

    public SplitBins(VoxelGrid grid)
    {
        _startBinsByAxis = CreateBins();
        _endBinsByAxis = CreateBins();
        var longestAxisCount = Math.Max(
            grid.CellCountZ,
            Math.Max(grid.CellCountX, grid.CellCountY));
        _lowerEmptyVolumes = new double[longestAxisCount];
        _upperEmptyVolumes = new double[longestAxisCount];

        Bin[][] CreateBins()
            =>
            [
                new Bin[grid.CellCountX],
                new Bin[grid.CellCountY],
                new Bin[grid.CellCountZ]
            ];
    }

    // Populates the occupancy bins and returns the bounds of all occupied voxels.
    public VoxelBounds FillBins(ReadOnlySpan<VoxelBounds> boxes, VoxelBounds bounds)
    {
        for (var axis = Axis3d.X; axis <= Axis3d.Z; axis++)
        {
            var (start, end) = bounds[axis];
            _startBinsByAxis[(int)axis].AsSpan(start..end).Fill(Bin.Empty);
            _endBinsByAxis[(int)axis].AsSpan(start..end).Fill(Bin.Empty);
        }

        foreach (var (xStart, xEnd, yStart, yEnd, zStart, zEnd) in boxes)
        {
            var cellCountX = xEnd - xStart;
            var cellCountY = yEnd - yStart;
            var cellCountZ = zEnd - zStart;
            Bin sliceX = new(cellCountY * cellCountZ, yStart, yEnd, zStart, zEnd);
            Bin sliceY = new(cellCountX * cellCountZ, xStart, xEnd, zStart, zEnd);
            Bin sliceZ = new(cellCountX * cellCountY, xStart, xEnd, yStart, yEnd);
            _startBinsByAxis[(int)Axis3d.X][xStart].Add(sliceX);
            _startBinsByAxis[(int)Axis3d.Y][yStart].Add(sliceY);
            _startBinsByAxis[(int)Axis3d.Z][zStart].Add(sliceZ);
            _endBinsByAxis[(int)Axis3d.X][xEnd - 1].Add(sliceX);
            _endBinsByAxis[(int)Axis3d.Y][yEnd - 1].Add(sliceY);
            _endBinsByAxis[(int)Axis3d.Z][zEnd - 1].Add(sliceZ);
        }

        var (cellXStart, cellXEnd) = CountVoxels(Axis3d.X);
        var (cellYStart, cellYEnd) = CountVoxels(Axis3d.Y);
        var (cellZStart, cellZEnd) = CountVoxels(Axis3d.Z);
        return new(cellXStart, cellXEnd, cellYStart, cellYEnd, cellZStart, cellZEnd);

        // Compute each slice's voxel count with a running total. Add boxes as
        // they begin and subtract them after their last slice.
        (int Start, int End) CountVoxels(Axis3d axis)
        {
            var startBins = _startBinsByAxis[(int)axis];
            var endBins = _endBinsByAxis[(int)axis];
            var (start, end) = bounds[axis];
            var voxelCount = 0L;
            for (var binIndex = start; binIndex < end; binIndex++)
            {
                var endingVoxelCount = endBins[binIndex].VoxelCount;
                voxelCount += startBins[binIndex].VoxelCount;
                startBins[binIndex].VoxelCount = voxelCount;
                endBins[binIndex].VoxelCount = voxelCount;
                voxelCount -= endingVoxelCount;
            }

            while (startBins[start].VoxelCount == 0)
                start++;
            while (startBins[end - 1].VoxelCount == 0)
                end--;
            return (start, end);
        }
    }

    // Returns ordered extreme occupied cell corners at each X,
    // the only candidates for the hull.
    public ReadOnlySpan<Point2d> GetOutlineCorners(VoxelBounds bounds)
    {
        _outlineCorners.Clear();
        for (var x = bounds.CellXStart; x <= bounds.CellXEnd; x++)
        {
            // Boxes starting at this grid line occupy cell x.
            // Boxes ending here occupy cell x - 1.
            var startBin = x < bounds.CellXEnd
                ? _startBinsByAxis[(int)Axis3d.X][x]
                : Bin.Empty;
            var endBin = x > bounds.CellXStart
                ? _endBinsByAxis[(int)Axis3d.X][x - 1]
                : Bin.Empty;
            var lowestY = Math.Min(startBin.FirstAxisStart, endBin.FirstAxisStart);
            var highestY = Math.Max(startBin.FirstAxisEnd, endBin.FirstAxisEnd);
            if (lowestY > highestY)
                continue;

            _outlineCorners.Add(new(x, lowestY));
            _outlineCorners.Add(new(x, highestY));
        }
        return CollectionsMarshal.AsSpan(_outlineCorners);
    }

    // Finds the axis-aligned split that minimizes the total empty volume
    // of the two resulting bounding boxes. Only planes where boxes start
    // or end need testing. Ties favor Z, then Y, then X.
    public (Axis3d Axis, int SplitIndex) FindBestSplit(VoxelBounds bounds)
    {
        var minEmptyVolume = double.MaxValue;
        var bestAxis = Axis3d.Z;
        var bestSplitIndex = 0;
        ReadOnlySpan<Axis3d> axes = [Axis3d.Z, Axis3d.Y, Axis3d.X];
        foreach (var axis in axes)
        {
            var (start, end) = bounds[axis];
            if (end - start < 2)
                continue;

            var startBins = _startBinsByAxis[(int)axis].AsSpan(start..end);
            var endBins = _endBinsByAxis[(int)axis].AsSpan(start..end);
            ComputeEmptyVolumes(startBins, _lowerEmptyVolumes, isReversed: false);
            ComputeEmptyVolumes(endBins, _upperEmptyVolumes, isReversed: true);
            for (var splitOffset = 1; splitOffset < end - start; splitOffset++)
            {
                if (!startBins[splitOffset].HasBoxes
                    && !endBins[splitOffset - 1].HasBoxes)
                    continue;

                var emptyVolume
                    = _lowerEmptyVolumes[splitOffset - 1]
                        + _upperEmptyVolumes[splitOffset];
                if (emptyVolume < minEmptyVolume)
                    (minEmptyVolume, bestAxis, bestSplitIndex)
                        = (emptyVolume, axis, start + splitOffset);
            }
        }
        return (bestAxis, bestSplitIndex);

        // Counts the empty voxels in the bounding box of each prefix or suffix
        // of bins.
        static void ComputeEmptyVolumes(
            ReadOnlySpan<Bin> bins,
            Span<double> emptyVolumes,
            bool isReversed)
        {
            var minBinIndex = int.MaxValue;
            var maxBinIndex = int.MinValue;
            var totalBin = Bin.Empty;
            for (var stepIndex = 0; stepIndex < bins.Length; stepIndex++)
            {
                var binIndex = isReversed ? bins.Length - 1 - stepIndex : stepIndex;
                var bin = bins[binIndex];
                if (bin.VoxelCount > 0)
                {
                    minBinIndex = Math.Min(minBinIndex, binIndex);
                    maxBinIndex = Math.Max(maxBinIndex, binIndex);
                    totalBin.Add(bin);
                }
                emptyVolumes[binIndex] = totalBin.VoxelCount == 0
                    ? 0
                    : (maxBinIndex - minBinIndex + 1.0)
                        * (totalBin.FirstAxisEnd - totalBin.FirstAxisStart)
                        * (totalBin.SecondAxisEnd - totalBin.SecondAxisStart)
                        - totalBin.VoxelCount;
            }
        }
    }

    // Stores a slice's voxel count and the bounds of the boxes that start or end in
    // it on the other two axes. First and Second refer to the remaining two axes in
    // X, Y, Z order.
    private record struct Bin(
        long VoxelCount,
        int FirstAxisStart,
        int FirstAxisEnd,
        int SecondAxisStart,
        int SecondAxisEnd)
    {
        public static Bin Empty
            => new(0, int.MaxValue, int.MinValue, int.MaxValue, int.MinValue);

        public bool HasBoxes
            => FirstAxisStart < FirstAxisEnd;

        public void Add(in Bin other)
        {
            VoxelCount += other.VoxelCount;
            FirstAxisStart = Math.Min(FirstAxisStart, other.FirstAxisStart);
            FirstAxisEnd = Math.Max(FirstAxisEnd, other.FirstAxisEnd);
            SecondAxisStart = Math.Min(SecondAxisStart, other.SecondAxisStart);
            SecondAxisEnd = Math.Max(SecondAxisEnd, other.SecondAxisEnd);
        }
    }
}
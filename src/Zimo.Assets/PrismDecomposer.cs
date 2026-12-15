using System.Collections.Immutable;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets;

using Block = (
    int ColumnStart,
    int ColumnEnd,
    int RowStart,
    int RowEnd,
    int LayerStart,
    int LayerEnd);
using Piece = (
    ConvexPolygon2d Footprint,
    int LayerStart,
    int LayerEnd,
    long Volume);
using SliceStatistics = (
    long CellCount,
    int MinFirstIndex,
    int MaxFirstIndex,
    int MinSecondIndex,
    int MaxSecondIndex);

/// <summary>
/// Provides convex prism decomposition of voxelized solids.
/// </summary>
/// <remarks>
/// Guillotine cuts minimize empty volume in the resulting bounding boxes. The
/// djacent pieces then merge in order of increasing added volume within the
/// specified tolerance. Note that footprints are limited to 
/// <see cref="ConvexPolygon2d.MaxVertexCount"/> vertices.
/// Based on V-HACD's splitting and HACD's and CoACD's merging.
/// </remarks>
public static class PrismDecomposer
{
    // Tolerance for cell centers on footprint edges, in cell units.
    private const double EdgeTolerance = 1e-9;

    /// <summary>
    /// Decomposes a solid into convex prisms in the scene frame.
    /// </summary>
    /// <param name="solid">The voxelized solid.</param>
    /// <param name="tolerance">
    /// Maximum distance, in meters, from a covered cell center to the nearest
    /// solid cell center.
    /// </param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="tolerance"/> is negative.
    /// </exception>
    public static ImmutableArray<ConvexPrism> Decompose(
        SpanField solid,
        double tolerance)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(tolerance);

        var region = solid.Dilate(tolerance / solid.CellSize);
        return Merge(solid, region, Split(solid));
    }
    
    // Recursively splits blocks until each convex prism covers
    // only solid cell centers.
    private static List<(Block Block, Piece Piece)> Split(SpanField solid)
    {
        var columnStatistics = new SliceStatistics[solid.ColumnCount];
        var rowStatistics = new SliceStatistics[solid.RowCount];
        var layerStatistics = new SliceStatistics[solid.LayerCount];
        var longestAxisLength = Math.Max(
            solid.LayerCount,
            Math.Max(solid.ColumnCount, solid.RowCount));
        var prefixExcess = new double[longestAxisLength];
        var suffixExcess = new double[longestAxisLength];

        List<(Block Block, Piece Piece)> leaves = [];
        Stack<Block> blocks = new();
        blocks.Push((
            0,
            solid.ColumnCount,
            0,
            solid.RowCount,
            0,
            solid.LayerCount));
        while (blocks.TryPop(out var block))
        {
            if (ComputeStatistics(
                    solid,
                    block,
                    columnStatistics,
                    rowStatistics,
                    layerStatistics) is not { } occupied)
                continue;

            // Collects the outermost occupied cell corners in each column.
            List<Point2d> corners = [];
            for (
                var columnIndex = occupied.ColumnStart;
                columnIndex < occupied.ColumnEnd;
                columnIndex++)
            {
                var statistics = columnStatistics[columnIndex];
                if (statistics.CellCount == 0)
                    continue;

                corners.Add(new(columnIndex, statistics.MinFirstIndex));
                corners.Add(new(columnIndex + 1, statistics.MinFirstIndex));
                corners.Add(new(columnIndex, statistics.MaxFirstIndex + 1));
                corners.Add(new(columnIndex + 1, statistics.MaxFirstIndex + 1));
            }
            var footprint = ConvexPolygon2d.CreateEnclosing([.. corners]);
            if (TryCountCoveredColumns(
                solid,
                footprint,
                occupied.LayerStart,
                occupied.LayerEnd,
                out var columnCount))
            {
                leaves.Add((occupied, (
                    footprint,
                    occupied.LayerStart,
                    occupied.LayerEnd,
                    (long)columnCount * (occupied.LayerEnd - occupied.LayerStart))));
                continue;
            }

            var (lower, upper) = FindBestCut(
                occupied,
                columnStatistics,
                rowStatistics,
                layerStatistics,
                prefixExcess,
                suffixExcess);
            blocks.Push(upper);
            blocks.Push(lower);
        }
        return leaves;
    }

    // Computes cell counts and bounds per slice, and returns 
    // the occupied block bounds.
    private static Block? ComputeStatistics(
        SpanField solid,
        Block block,
        Span<SliceStatistics> columnStatistics,
        Span<SliceStatistics> rowStatistics,
        Span<SliceStatistics> layerStatistics)
    {
        SliceStatistics empty
            = (0, int.MaxValue, int.MinValue, int.MaxValue, int.MinValue);
        columnStatistics[block.ColumnStart..block.ColumnEnd].Fill(empty);
        rowStatistics[block.RowStart..block.RowEnd].Fill(empty);
        layerStatistics[block.LayerStart..block.LayerEnd].Fill(empty);

        var bottomLayerIndices = solid.BottomLayerIndices;
        var topLayerIndices = solid.TopLayerIndices;
        var isEmpty = true;
        for (var rowIndex = block.RowStart; rowIndex < block.RowEnd; rowIndex++)
            for (
                var columnIndex = block.ColumnStart;
                columnIndex < block.ColumnEnd;
                columnIndex++)
            {
                var spans
                    = solid.GetSpanRange(solid.GetCellIndex(columnIndex, rowIndex));
                for (
                    var spanIndex = spans.Start.Value;
                    spanIndex < spans.End.Value;
                    spanIndex++)
                {
                    var bottom
                        = Math.Max(bottomLayerIndices[spanIndex], block.LayerStart);
                    var top = Math.Min(topLayerIndices[spanIndex], block.LayerEnd);
                    if (bottom >= top)
                        continue;

                    isEmpty = false;
                    var cellCount = top - bottom;
                    Add(
                        ref columnStatistics[columnIndex],
                        cellCount,
                        rowIndex,
                        bottom,
                        top - 1);
                    Add(
                        ref rowStatistics[rowIndex],
                        cellCount,
                        columnIndex,
                        bottom,
                        top - 1);
                    for (var layerIndex = bottom; layerIndex < top; layerIndex++)
                        Add(
                            ref layerStatistics[layerIndex],
                            1,
                            columnIndex,
                            rowIndex,
                            rowIndex);
                }
            }
        if (isEmpty)
            return null;

        var (columnStart, columnEnd)
            = FindOccupied(columnStatistics, block.ColumnStart, block.ColumnEnd);
        var (rowStart, rowEnd)
            = FindOccupied(rowStatistics, block.RowStart, block.RowEnd);
        var (layerStart, layerEnd)
            = FindOccupied(layerStatistics, block.LayerStart, block.LayerEnd);
        return (columnStart, columnEnd, rowStart, rowEnd, layerStart, layerEnd);

        static void Add(
            ref SliceStatistics statistics,
            int cellCount,
            int firstIndex,
            int minSecondIndex,
            int maxSecondIndex)
        {
            statistics.CellCount += cellCount;
            statistics.MinFirstIndex
                = Math.Min(statistics.MinFirstIndex, firstIndex);
            statistics.MaxFirstIndex
                = Math.Max(statistics.MaxFirstIndex, firstIndex);
            statistics.MinSecondIndex
                = Math.Min(statistics.MinSecondIndex, minSecondIndex);
            statistics.MaxSecondIndex
                = Math.Max(statistics.MaxSecondIndex, maxSecondIndex);
        }

        static (int Start, int End) FindOccupied(
            ReadOnlySpan<SliceStatistics> statistics,
            int start,
            int end)
        {
            while (statistics[start].CellCount == 0)
                start++;
            while (statistics[end - 1].CellCount == 0)
                end--;
            return (start, end);
        }
    }

    // Finds the axis-aligned cut that minimizes empty volume in both bounding boxes.
    // Ties favor layers, then rows, then columns.
    private static (Block Lower, Block Upper) FindBestCut(
        Block block,
        ReadOnlySpan<SliceStatistics> columnStatistics,
        ReadOnlySpan<SliceStatistics> rowStatistics,
        ReadOnlySpan<SliceStatistics> layerStatistics,
        Span<double> prefixExcess,
        Span<double> suffixExcess)
    {
        var bestExcess = double.MaxValue;
        var bestAxisIndex = 0;
        var bestCutIndex = 0;
        ReadOnlySpan<(int Start, int End)> axes =
        [
            (block.LayerStart, block.LayerEnd),
            (block.RowStart, block.RowEnd),
            (block.ColumnStart, block.ColumnEnd)
        ];
        for (var axisIndex = 0; axisIndex < axes.Length; axisIndex++)
        {
            var (start, end) = axes[axisIndex];
            if (end - start < 2)
                continue;

            var statistics = (axisIndex switch
            {
                0 => layerStatistics,
                1 => rowStatistics,
                _ => columnStatistics
            })[start..end];
            ComputeExcess(statistics, prefixExcess, isReversed: false);
            ComputeExcess(statistics, suffixExcess, isReversed: true);
            for (var cutIndex = 1; cutIndex < statistics.Length; cutIndex++)
            {
                var excess = prefixExcess[cutIndex - 1] + suffixExcess[cutIndex];
                if (excess < bestExcess)
                {
                    bestExcess = excess;
                    bestAxisIndex = axisIndex;
                    bestCutIndex = start + cutIndex;
                }
            }
        }

        return bestAxisIndex switch
        {
            0 => (block with { LayerEnd = bestCutIndex },
                block with { LayerStart = bestCutIndex }),
            1 => (block with { RowEnd = bestCutIndex },
                block with { RowStart = bestCutIndex }),
            _ => (block with { ColumnEnd = bestCutIndex },
                block with { ColumnStart = bestCutIndex })
        };
    }

    // Counts empty cells in the bounding box of each prefix or suffix of slices.
    private static void ComputeExcess(
        ReadOnlySpan<SliceStatistics> statistics,
        Span<double> excess,
        bool isReversed)
    {
        var (minIndex, maxIndex) = (int.MaxValue, int.MinValue);
        var (minFirstIndex, maxFirstIndex) = (int.MaxValue, int.MinValue);
        var (minSecondIndex, maxSecondIndex) = (int.MaxValue, int.MinValue);
        var cellCount = 0L;
        for (var step = 0; step < statistics.Length; step++)
        {
            var index = isReversed ? statistics.Length - 1 - step : step;
            var slice = statistics[index];
            if (slice.CellCount > 0)
            {
                minIndex = Math.Min(minIndex, index);
                maxIndex = Math.Max(maxIndex, index);
                minFirstIndex = Math.Min(minFirstIndex, slice.MinFirstIndex);
                maxFirstIndex = Math.Max(maxFirstIndex, slice.MaxFirstIndex);
                minSecondIndex = Math.Min(minSecondIndex, slice.MinSecondIndex);
                maxSecondIndex = Math.Max(maxSecondIndex, slice.MaxSecondIndex);
                cellCount += slice.CellCount;
            }
            excess[index] = cellCount == 0
                ? 0
                : (maxIndex - minIndex + 1.0)
                    * (maxFirstIndex - minFirstIndex + 1)
                    * (maxSecondIndex - minSecondIndex + 1)
                    - cellCount;
        }
    }

    // Merges adjacent pieces in order of increasing added volume,
    // keeping covered cell centers within the tolerance region.
    private static ImmutableArray<ConvexPrism> Merge(
        SpanField solid,
        SpanField region,
        List<(Block Block, Piece Piece)> leaves)
    {
        List<Piece> pieces = [.. leaves.Select(leaf => leaf.Piece)];
        List<HashSet<int>> neighbors = [.. leaves.Select(_ => new HashSet<int>())];
        AddTouchingBlocks(leaves, neighbors);

        PriorityQueue<
            (int FirstIndex, int SecondIndex, Piece Joint),
            (long, int, int)> queue = new();
        for (var firstIndex = 0; firstIndex < pieces.Count; firstIndex++)
            foreach (var secondIndex in neighbors[firstIndex])
                if (firstIndex < secondIndex)
                    EnqueueMerge(firstIndex, secondIndex);

        List<bool> isMerged = [.. pieces.Select(_ => false)];
        while (queue.TryDequeue(out var merge, out _))
        {
            var (firstIndex, secondIndex, joint) = merge;
            if (isMerged[firstIndex] || isMerged[secondIndex])
                continue;

            isMerged[firstIndex] = true;
            isMerged[secondIndex] = true;
            var jointIndex = pieces.Count;
            pieces.Add(joint);
            isMerged.Add(false);
            HashSet<int> jointNeighbors
                = [.. neighbors[firstIndex], .. neighbors[secondIndex]];
            jointNeighbors.Remove(firstIndex);
            jointNeighbors.Remove(secondIndex);
            neighbors.Add(jointNeighbors);
            foreach (var neighborIndex in jointNeighbors)
            {
                neighbors[neighborIndex].Remove(firstIndex);
                neighbors[neighborIndex].Remove(secondIndex);
                neighbors[neighborIndex].Add(jointIndex);
                EnqueueMerge(neighborIndex, jointIndex);
            }
        }

        var cellSize = solid.CellSize;
        var prisms = ImmutableArray.CreateBuilder<ConvexPrism>();
        Span<Point2d> vertices = stackalloc Point2d[ConvexPolygon2d.MaxVertexCount];
        for (var pieceIndex = 0; pieceIndex < pieces.Count; pieceIndex++)
        {
            if (isMerged[pieceIndex])
                continue;

            var (footprint, layerStart, layerEnd, _) = pieces[pieceIndex];
            var cellVertices = footprint.Vertices.AsSpan();
            for (
                var vertexIndex = 0;
                vertexIndex < cellVertices.Length;
                vertexIndex++)
                vertices[vertexIndex] = new(
                    solid.Origin.X + cellVertices[vertexIndex].X * cellSize,
                    solid.Origin.Y + cellVertices[vertexIndex].Y * cellSize);
            prisms.Add(new(
                new(vertices[..cellVertices.Length]),
                solid.BottomHeight + layerStart * cellSize,
                solid.BottomHeight + layerEnd * cellSize));
        }
        return prisms.ToImmutable();

        // Queues a merge if the resulting prism stays within the tolerance region.
        void EnqueueMerge(int firstIndex, int secondIndex)
        {
            var (firstFootprint, firstStart, firstEnd, firstVolume)
                = pieces[firstIndex];
            var (secondFootprint, secondStart, secondEnd, secondVolume)
                = pieces[secondIndex];
            var footprint = ConvexPolygon2d.CreateEnclosing(
                [.. firstFootprint.Vertices, .. secondFootprint.Vertices]);
            var layerStart = Math.Min(firstStart, secondStart);
            var layerEnd = Math.Max(firstEnd, secondEnd);
            if (!TryCountCoveredColumns(
                region,
                footprint,
                layerStart,
                layerEnd,
                out var columnCount))
                return;

            var volume = (long)columnCount * (layerEnd - layerStart);
            queue.Enqueue(
                (firstIndex, secondIndex, (footprint, layerStart, layerEnd, volume)),
                (volume - firstVolume - secondVolume, firstIndex, secondIndex));
        }
    }

    // Registers blocks that share part of a face as neighbors.
    private static void AddTouchingBlocks(
        List<(Block Block, Piece Piece)> leaves,
        List<HashSet<int>> neighbors)
    {
        for (var axisIndex = 0; axisIndex < 3; axisIndex++)
        {
            Dictionary<int, List<int>> leafIndicesByStart = [];
            for (var leafIndex = 0; leafIndex < leaves.Count; leafIndex++)
            {
                var start = GetRange(leaves[leafIndex].Block, axisIndex).Start;
                if (!leafIndicesByStart.TryGetValue(start, out var leafIndices))
                    leafIndicesByStart[start] = leafIndices = [];
                leafIndices.Add(leafIndex);
            }

            for (var leafIndex = 0; leafIndex < leaves.Count; leafIndex++)
            {
                var block = leaves[leafIndex].Block;
                var end = GetRange(block, axisIndex).End;
                if (!leafIndicesByStart.TryGetValue(end, out var candidateIndices))
                    continue;

                foreach (var candidateIndex in candidateIndices)
                {
                    var candidate = leaves[candidateIndex].Block;
                    var isTouching = true;
                    for (
                        var otherAxisIndex = 0;
                        otherAxisIndex < 3;
                        otherAxisIndex++)
                    {
                        if (otherAxisIndex == axisIndex)
                            continue;

                        var range = GetRange(block, otherAxisIndex);
                        var candidateRange = GetRange(candidate, otherAxisIndex);
                        isTouching &= candidateRange.Start < range.End
                            && range.Start < candidateRange.End;
                    }
                    if (isTouching)
                    {
                        neighbors[leafIndex].Add(candidateIndex);
                        neighbors[candidateIndex].Add(leafIndex);
                    }
                }
            }
        }

        static (int Start, int End) GetRange(Block block, int axisIndex)
            => axisIndex switch
            {
                0 => (block.ColumnStart, block.ColumnEnd),
                1 => (block.RowStart, block.RowEnd),
                _ => (block.LayerStart, block.LayerEnd)
            };
    }

    // Counts columns whose centers lie inside the footprint.
    // Fails if any covered column lacks a span enclosing the full layer range.
    private static bool TryCountCoveredColumns(
        SpanField field,
        ConvexPolygon2d footprint,
        int layerStart,
        int layerEnd,
        out int columnCount)
    {
        var vertices = footprint.Vertices.AsSpan();
        var minY = double.MaxValue;
        var maxY = double.MinValue;
        foreach (var vertex in vertices)
        {
            minY = Math.Min(minY, vertex.Y);
            maxY = Math.Max(maxY, vertex.Y);
        }

        var bottomLayerIndices = field.BottomLayerIndices;
        var topLayerIndices = field.TopLayerIndices;
        var coveredCount = 0;
        columnCount = 0;
        var firstRowIndex
            = Math.Max((int)Math.Ceiling(minY - 0.5 - EdgeTolerance), 0);
        var lastRowIndex = Math.Min(
            (int)Math.Floor(maxY - 0.5 + EdgeTolerance),
            field.RowCount - 1);
        for (var rowIndex = firstRowIndex; rowIndex <= lastRowIndex; rowIndex++)
        {
            // Finds the intersections of the row centerline with the footprint.
            var y = rowIndex + 0.5;
            var minX = double.MaxValue;
            var maxX = double.MinValue;
            for (var vertexIndex = 0; vertexIndex < vertices.Length; vertexIndex++)
            {
                var start = vertices[vertexIndex];
                var end = vertices[(vertexIndex + 1) % vertices.Length];
                if (Math.Min(start.Y, end.Y) > y + EdgeTolerance
                    || Math.Max(start.Y, end.Y) < y - EdgeTolerance)
                    continue;

                // Includes both endpoints of horizontal edges on the centerline.
                if (Math.Abs(end.Y - start.Y) <= EdgeTolerance)
                {
                    minX = Math.Min(minX, Math.Min(start.X, end.X));
                    maxX = Math.Max(maxX, Math.Max(start.X, end.X));
                    continue;
                }

                var x = start.X
                    + (y - start.Y) * (end.X - start.X) / (end.Y - start.Y);
                minX = Math.Min(minX, x);
                maxX = Math.Max(maxX, x);
            }

            var firstColumnIndex
                = Math.Max((int)Math.Ceiling(minX - 0.5 - EdgeTolerance), 0);
            var lastColumnIndex = Math.Min(
                (int)Math.Floor(maxX - 0.5 + EdgeTolerance),
                field.ColumnCount - 1);
            for (
                var columnIndex = firstColumnIndex;
                columnIndex <= lastColumnIndex;
                columnIndex++)
            {
                var isCovered = false;
                var spans
                    = field.GetSpanRange(field.GetCellIndex(columnIndex, rowIndex));
                for (
                    var spanIndex = spans.Start.Value;
                    spanIndex < spans.End.Value && !isCovered;
                    spanIndex++)
                    isCovered = bottomLayerIndices[spanIndex] <= layerStart
                        && topLayerIndices[spanIndex] >= layerEnd;
                if (!isCovered)
                    return false;

                coveredCount++;
            }
        }
        columnCount = coveredCount;
        return true;
    }
}
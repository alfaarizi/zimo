using System.Collections.Immutable;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using CellRectangle = (
    int MinColumnIndex,
    int MaxColumnIndex,
    int MinRowIndex,
    int MaxRowIndex);

namespace Zimo.Assets;

/// <summary>
/// Provides greedy guillotine decomposition of heightfields into convex prisms.
/// </summary>
/// <remarks>
/// The cuts partition the occupied cells into regions, which are the occupied cells of
/// a grid rectangle. Each step makes the cut, in any region, that removes the most
/// excess volume. This is a 2.5D variant of V-HACD's plane clipping.
/// </remarks>
public static class GuillotineDecomposer
{
    /// <summary>Decomposes a heightfield into convex prisms.</summary>
    /// <returns>
    /// At most <paramref name="maxPrismCount"/> prisms and their cuts, fewer once no
    /// cut removes excess volume.
    /// </returns>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="maxPrismCount"/> is not positive.
    /// </exception>
    public static GuillotineDecomposition Decompose(
        Heightfield heightfield,
        int maxPrismCount)
    {
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(maxPrismCount);

        // Buffers indexed by grid column and row, shared by every region.
        var columnStatistics = new CellStatistics[heightfield.ColumnCount];
        var rowStatistics = new CellStatistics[heightfield.RowCount];
        var suffixExcessVolumes
            = new double[Math.Max(heightfield.ColumnCount, heightfield.RowCount)];

        var whole = CreateRegion(
            (0, heightfield.ColumnCount - 1, 0, heightfield.RowCount - 1));
        if (whole.Statistics.Count == 0)
            return new([], []);

        List<(CellStatistics Statistics, GuillotineCut BestCut)> regions = [whole];
        var cuts = ImmutableArray.CreateBuilder<GuillotineCut>();
        while (regions.Count < maxPrismCount)
        {
            var bestRegionIndex = 0;
            for (var regionIndex = 1; regionIndex < regions.Count; regionIndex++)
                if (regions[regionIndex].BestCut.RemovedVolume
                    > regions[bestRegionIndex].BestCut.RemovedVolume)
                    bestRegionIndex = regionIndex;
            var (statistics, cut) = regions[bestRegionIndex];
            if (cut.RemovedVolume <= 0)
                break;

            // The cut line splits the region's bounding rectangle in two.
            CellRectangle bounds = (
                statistics.MinColumnIndex,
                statistics.MaxColumnIndex,
                statistics.MinRowIndex,
                statistics.MaxRowIndex);
            var (lowerRectangle, upperRectangle) = cut.Axis == Axis2d.X
                ? (bounds with { MaxColumnIndex = cut.LineIndex - 1 },
                    bounds with { MinColumnIndex = cut.LineIndex })
                : (bounds with { MaxRowIndex = cut.LineIndex - 1 },
                    bounds with { MinRowIndex = cut.LineIndex });
            cuts.Add(cut);
            regions.RemoveAt(bestRegionIndex);
            regions.Add(CreateRegion(lowerRectangle));
            regions.Add(CreateRegion(upperRectangle));
        }

        return new(
            [.. regions.Select(
                region => CreatePrism(heightfield, region.Statistics))],
            cuts.ToImmutable());

        (CellStatistics Statistics, GuillotineCut BestCut) CreateRegion(
            CellRectangle rectangle)
            => FindBestCut(
                heightfield,
                rectangle,
                columnStatistics,
                rowStatistics,
                suffixExcessVolumes);
    }

    // Accumulates the occupied cells of the rectangle per column and per row in one
    // pass, then takes the line with the most gain on either axis.
    private static (CellStatistics Statistics, GuillotineCut BestCut) FindBestCut(
        Heightfield heightfield,
        CellRectangle rectangle,
        CellStatistics[] columnStatistics,
        CellStatistics[] rowStatistics,
        double[] suffixExcessVolumes)
    {
        var (minColumnIndex, maxColumnIndex, minRowIndex, maxRowIndex) = rectangle;
        var bottomHeights = heightfield.BottomHeights;
        var topHeights = heightfield.TopHeights;
        columnStatistics.AsSpan(minColumnIndex..(maxColumnIndex + 1))
            .Fill(CellStatistics.Empty);
        rowStatistics.AsSpan(minRowIndex..(maxRowIndex + 1))
            .Fill(CellStatistics.Empty);

        var regionStatistics = CellStatistics.Empty;
        for (var rowIndex = minRowIndex; rowIndex <= maxRowIndex; rowIndex++)
            for (
                var columnIndex = minColumnIndex;
                columnIndex <= maxColumnIndex;
                columnIndex++)
            {
                var cellIndex = heightfield.GetCellIndex(columnIndex, rowIndex);
                var bottomHeight = bottomHeights[cellIndex];
                var topHeight = topHeights[cellIndex];

                // An empty cell has its bottom above its top.
                if (bottomHeight > topHeight)
                    continue;

                regionStatistics.Add(columnIndex, rowIndex, bottomHeight, topHeight);
                columnStatistics[columnIndex]
                    .Add(columnIndex, rowIndex, bottomHeight, topHeight);
                rowStatistics[rowIndex]
                    .Add(columnIndex, rowIndex, bottomHeight, topHeight);
            }

        if (regionStatistics.Count == 0)
            return (regionStatistics, default);

        // Lines lie between the first and last occupied column or row. X wins ties.
        var regionExcessVolume = regionStatistics.ExcessVolume;
        var occupiedColumns
            = regionStatistics.MinColumnIndex..(regionStatistics.MaxColumnIndex + 1);
        var occupiedRows
            = regionStatistics.MinRowIndex..(regionStatistics.MaxRowIndex + 1);
        var (columnLineOffset, columnGain) = FindBestLine(
            columnStatistics.AsSpan(occupiedColumns),
            regionExcessVolume,
            suffixExcessVolumes);
        var (rowLineOffset, rowGain) = FindBestLine(
            rowStatistics.AsSpan(occupiedRows),
            regionExcessVolume,
            suffixExcessVolumes);
        var bestCut = rowGain > columnGain
            ? CreateCut(
                heightfield,
                regionStatistics,
                Axis2d.Y,
                regionStatistics.MinRowIndex + rowLineOffset,
                rowGain)
            : CreateCut(
                heightfield,
                regionStatistics,
                Axis2d.X,
                regionStatistics.MinColumnIndex + columnLineOffset,
                columnGain);
        return (regionStatistics, bestCut);
    }

    // The line with the most gain, from prefix statistics and suffix excess volumes,
    // so O(slices). A slice is one column or row of the region, and line i lies
    // before slice i. Gain 0 means no line removes volume.
    private static (int LineIndex, double Gain) FindBestLine(
        ReadOnlySpan<CellStatistics> sliceStatistics,
        double regionExcessVolume,
        Span<double> suffixExcessVolumes)
    {
        var suffixStatistics = CellStatistics.Empty;
        var lastSliceIndex = sliceStatistics.Length - 1;
        for (var sliceIndex = lastSliceIndex; sliceIndex > 0; sliceIndex--)
        {
            suffixStatistics.Merge(sliceStatistics[sliceIndex]);
            suffixExcessVolumes[sliceIndex] = suffixStatistics.ExcessVolume;
        }

        var bestLine = (LineIndex: 0, Gain: 0d);
        var prefixStatistics = CellStatistics.Empty;
        for (var lineIndex = 1; lineIndex < sliceStatistics.Length; lineIndex++)
        {
            prefixStatistics.Merge(sliceStatistics[lineIndex - 1]);
            var gain = regionExcessVolume
                - prefixStatistics.ExcessVolume
                - suffixExcessVolumes[lineIndex];
            if (gain > bestLine.Gain)
                bestLine = (lineIndex, gain);
        }

        return bestLine;
    }

    // Gain converts from cell-meters to cubic meters.
    private static GuillotineCut CreateCut(
        Heightfield heightfield,
        in CellStatistics regionStatistics,
        Axis2d axis,
        int lineIndex,
        double gain)
    {
        var origin = heightfield.Origin;
        var cellSize = heightfield.CellSize;
        var removedVolume = gain * cellSize * cellSize;
        if (axis == Axis2d.X)
        {
            var lineX = origin.X + lineIndex * cellSize;
            return new(
                axis,
                lineIndex,
                new(lineX, origin.Y + regionStatistics.MinRowIndex * cellSize),
                new(lineX, origin.Y + (regionStatistics.MaxRowIndex + 1) * cellSize),
                removedVolume);
        }

        var lineY = origin.Y + lineIndex * cellSize;
        return new(
            axis,
            lineIndex,
            new(origin.X + regionStatistics.MinColumnIndex * cellSize, lineY),
            new(
                origin.X + (regionStatistics.MaxColumnIndex + 1) * cellSize,
                lineY),
            removedVolume);
    }

    // The footprint is the hull of the cells' squares. Only the lowest and highest
    // point on each x grid line can be a hull vertex, so this is O(cells + columns).
    private static ConvexPrism CreatePrism(
        Heightfield heightfield,
        in CellStatistics regionStatistics)
    {
        // The lowest and highest occupied row of each column of the region.
        var minColumnIndex = regionStatistics.MinColumnIndex;
        var columnCount = regionStatistics.MaxColumnIndex - minColumnIndex + 1;
        var minRowIndices = new int[columnCount];
        var maxRowIndices = new int[columnCount];
        Array.Fill(minRowIndices, int.MaxValue);
        Array.Fill(maxRowIndices, int.MinValue);
        for (
            var rowIndex = regionStatistics.MinRowIndex;
            rowIndex <= regionStatistics.MaxRowIndex;
            rowIndex++)
            for (var columnOffset = 0; columnOffset < columnCount; columnOffset++)
            {
                var cellIndex = heightfield.GetCellIndex(
                    minColumnIndex + columnOffset,
                    rowIndex);
                if (!heightfield.IsOccupied(cellIndex))
                    continue;

                minRowIndices[columnOffset]
                    = Math.Min(minRowIndices[columnOffset], rowIndex);
                maxRowIndices[columnOffset]
                    = Math.Max(maxRowIndices[columnOffset], rowIndex);
            }

        // An x grid line touches the columns on its left and right, so the points
        // come out sorted by x, then y.
        var origin = heightfield.Origin;
        var cellSize = heightfield.CellSize;
        List<Point2d> hullCandidates = [];
        for (var lineOffset = 0; lineOffset <= columnCount; lineOffset++)
        {
            var leftOffset = Math.Max(lineOffset - 1, 0);
            var rightOffset = Math.Min(lineOffset, columnCount - 1);
            var minRowIndex
                = Math.Min(minRowIndices[leftOffset], minRowIndices[rightOffset]);
            var maxRowIndex
                = Math.Max(maxRowIndices[leftOffset], maxRowIndices[rightOffset]);
            if (minRowIndex > maxRowIndex)
                continue;

            var lineX = origin.X + (minColumnIndex + lineOffset) * cellSize;
            hullCandidates.Add(new(lineX, origin.Y + minRowIndex * cellSize));
            hullCandidates.Add(new(lineX, origin.Y + (maxRowIndex + 1) * cellSize));
        }

        return new(
            ConvexPolygon2d.CreateEnclosing([.. hullCandidates]),
            regionStatistics.MinBottomHeight,
            regionStatistics.MaxTopHeight);
    }
}
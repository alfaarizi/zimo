using System.Runtime.InteropServices;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets.Voxels;

/// <summary>
/// Represents a voxelized solid as vertical spans on a 2D grid.
/// </summary>
/// <remarks>
/// Each column stores disjoint solid spans in ascending height order.
/// Based on Recast's rcHeightfield and rcCompactHeightfield span storage.
/// </remarks>
internal sealed class HeightField
{
    // Maximum vertices of a triangle clipped to one column.
    private const int MaxClippedVertexCount = 7;

    // Empty border for exterior flood filling.
    private const int BorderCellCount = 1;

    // Accounts for rounding in dilation radius calculations.
    private const double RadiusTolerance = 1e-9;

    private readonly int[] _firstSpanIndices;
    private readonly HeightFieldSpan[] _spans;

    private HeightField(
        VoxelGrid grid,
        int[] firstSpanIndices,
        HeightFieldSpan[] spans)
    {
        Grid = grid;
        _firstSpanIndices = firstSpanIndices;
        _spans = spans;
    }

    public VoxelGrid Grid { get; }

    /// <summary>Gets the number of spans in all columns.</summary>
    public int SpanCount
        => _spans.Length;

    /// <summary>Gets the spans of a column in ascending height order.</summary>
    public ReadOnlySpan<HeightFieldSpan> GetSpans(int columnIndex)
        => _spans.AsSpan(
            _firstSpanIndices[columnIndex].._firstSpanIndices[columnIndex + 1]);

    /// <summary>
    /// Counts the consecutive columns along the X-axis that contain the span,
    /// or returns 0 unless the column is the first of them.
    /// </summary>
    /// <remarks>The grid's empty border ends each row.</remarks>
    public int CountColumnsAlongX(int columnIndex, HeightFieldSpan span)
    {
        var columnCount = 0;
        if (!GetSpans(columnIndex - 1).Contains(span))
            while (GetSpans(columnIndex + columnCount).Contains(span))
                columnCount++;
        return columnCount;
    }

    /// <summary>
    /// Tests whether each column with a center inside the index-space footprint
    /// has a span covering <paramref name="cellZRange"/>.
    /// </summary>
    public bool ContainsPrism(
        ReadOnlySpan<Point2d> footprint,
        HeightFieldSpan cellZRange)
    {
        var grid = Grid;
        var (cellYStart, cellYEnd) = grid.GetCellYRangeInside(footprint);
        for (var cellY = cellYStart; cellY < cellYEnd; cellY++)
        {
            var (cellXStart, cellXEnd) = grid.GetCellXRangeInside(footprint, cellY);
            for (var cellX = cellXStart; cellX < cellXEnd; cellX++)
            {
                var columnIndex = grid.GetColumnIndex(cellX, cellY);
                var spanIndex = _firstSpanIndices[columnIndex];
                var endSpanIndex = _firstSpanIndices[columnIndex + 1];
                while (spanIndex < endSpanIndex
                    && !_spans[spanIndex].Contains(cellZRange))
                    spanIndex++;
                if (spanIndex == endSpanIndex)
                    return false;
            }
        }
        return true;
    }

    /// <summary>
    /// Rasterizes a triangle mesh into solid spans and fills interior gaps.
    /// </summary>
    /// <param name="mesh">The mesh, in the scene frame.</param>
    /// <param name="cellSize">The cell edge length, in meters.</param>
    /// <param name="minHeight">
    /// The height, in meters, below which surfaces are left out.
    /// </param>
    /// <remarks>
    /// Clips triangles to columns and marks their full height ranges. Then fills
    /// gaps disconnected from the exterior. Based on Recast's rasterizeTri, V-HACD's
    /// FLOOD_FILL, and Nav2's min_obstacle_height.
    /// </remarks>
    public static HeightField CreateFromMesh(
        TriangleMesh mesh,
        double cellSize,
        double minHeight = double.NegativeInfinity)
    {
        var grid = VoxelGrid.CreateEnclosing(
            mesh.Vertices,
            cellSize,
            BorderCellCount);
        var columnCount = grid.ColumnCount;
        var solidSpans = new HeightFieldBuilder(grid);

        // Reusable clipping buffers, swapped instead of copied.
        Span<Point3d> remainingPolygon = stackalloc Point3d[MaxClippedVertexCount];
        Span<Point3d> rowPolygon = stackalloc Point3d[MaxClippedVertexCount];
        Span<Point3d> columnPolygon = stackalloc Point3d[MaxClippedVertexCount];
        Span<Point3d> scratchPolygon = stackalloc Point3d[MaxClippedVertexCount];

        for (
            var triangleIndex = 0;
            triangleIndex < mesh.TriangleCount;
            triangleIndex++)
        {
            (remainingPolygon[0], remainingPolygon[1], remainingPolygon[2])
                = mesh.GetTriangle(triangleIndex);
            var remainingVertexCount = 3;
            var (triangleMinY, triangleMaxY) = Point3d.ComputeMinMax(
                remainingPolygon[..remainingVertexCount],
                Axis3d.Y);
            var firstCellY = grid.GetCellY(triangleMinY);
            var lastCellY = grid.GetCellY(triangleMaxY);

            for (var cellY = firstCellY; cellY <= lastCellY; cellY++)
            {
                // Uses the remaining polygon directly for the final row and column.
                var rowVertexCount = remainingVertexCount;
                if (cellY < lastCellY)
                {
                    var gridLineY = grid.Origin.Y + (cellY + 1) * cellSize;
                    (rowVertexCount, remainingVertexCount) = DividePolygon(
                        remainingPolygon[..remainingVertexCount],
                        rowPolygon,
                        scratchPolygon,
                        gridLineY,
                        Axis3d.Y);
                    Swap(ref remainingPolygon, ref scratchPolygon);
                }
                else
                {
                    Swap(ref rowPolygon, ref remainingPolygon);
                }

                if (rowVertexCount == 0)
                    continue;

                var (rowMinX, rowMaxX) = Point3d.ComputeMinMax(
                    rowPolygon[..rowVertexCount],
                    Axis3d.X);
                var rowFirstCellX = grid.GetCellX(rowMinX);
                var rowLastCellX = grid.GetCellX(rowMaxX);
                for (var cellX = rowFirstCellX; cellX <= rowLastCellX; cellX++)
                {
                    var columnVertexCount = rowVertexCount;
                    if (cellX < rowLastCellX)
                    {
                        var gridLineX = grid.Origin.X + (cellX + 1) * cellSize;
                        (columnVertexCount, rowVertexCount) = DividePolygon(
                            rowPolygon[..rowVertexCount],
                            columnPolygon,
                            scratchPolygon,
                            gridLineX,
                            Axis3d.X);
                        Swap(ref rowPolygon, ref scratchPolygon);
                    }
                    else
                    {
                        Swap(ref columnPolygon, ref rowPolygon);
                    }

                    if (columnVertexCount == 0)
                        continue;

                    var (columnMinZ, columnMaxZ) = Point3d.ComputeMinMax(
                        columnPolygon[..columnVertexCount],
                        Axis3d.Z);
                    if (columnMaxZ < minHeight)
                        continue;

                    // The clipped polygon intersects every cell in its height range.
                    solidSpans.AddSpan(
                        grid.GetColumnIndex(cellX, cellY),
                        new(
                            grid.GetCellZ(columnMinZ),
                            grid.GetCellZ(columnMaxZ) + 1));
                }
            }
        }
        var surface = solidSpans.ToHeightField();

        // Collects the gaps between consecutive spans in ascending height order,
        // as gaps open to the top or bottom of the grid are exterior already.
        var firstGapIndices = new int[columnCount + 1];
        List<(int ColumnIndex, int CellZStart, int CellZEnd, bool IsOutside)> gaps
            = [];
        for (var columnIndex = 0; columnIndex < columnCount; columnIndex++)
        {
            firstGapIndices[columnIndex] = gaps.Count;
            var spans = surface.GetSpans(columnIndex);
            for (var spanIndex = 1; spanIndex < spans.Length; spanIndex++)
                gaps.Add((
                    columnIndex,
                    spans[spanIndex - 1].CellZEnd,
                    spans[spanIndex].CellZStart,
                    false));
        }
        firstGapIndices[columnCount] = gaps.Count;

        // Flood fills exterior gaps through vertically overlapping neighbors,
        // from those beside a neighbor's open gap. The empty border keeps every
        // column with gaps off the edge of the grid.
        ReadOnlySpan<int> neighborOffsets
            = [-1, 1, -grid.CellCountX, grid.CellCountX];
        Queue<int> pendingGapIndices = new();
        for (var gapIndex = 0; gapIndex < gaps.Count; gapIndex++)
        {
            var (columnIndex, cellZStart, cellZEnd, _) = gaps[gapIndex];
            foreach (var neighborOffset in neighborOffsets)
            {
                var neighborSpans
                    = surface.GetSpans(columnIndex + neighborOffset);
                if (neighborSpans.IsEmpty
                    || cellZStart < neighborSpans[0].CellZStart
                    || cellZEnd > neighborSpans[^1].CellZEnd)
                {
                    MarkOutside(gapIndex);
                    break;
                }
            }
        }
        while (pendingGapIndices.TryDequeue(out var gapIndex))
        {
            var (columnIndex, cellZStart, cellZEnd, _) = gaps[gapIndex];
            foreach (var neighborOffset in neighborOffsets)
                for (
                    var neighborGapIndex
                        = firstGapIndices[columnIndex + neighborOffset];
                    neighborGapIndex
                        < firstGapIndices[columnIndex + neighborOffset + 1];
                    neighborGapIndex++)
                    if (!gaps[neighborGapIndex].IsOutside
                        && gaps[neighborGapIndex].CellZStart < cellZEnd
                        && cellZStart < gaps[neighborGapIndex].CellZEnd)
                        MarkOutside(neighborGapIndex);
        }

        // Fills interior gaps, which merges the spans around them.
        foreach (var (columnIndex, cellZStart, cellZEnd, isOutside) in gaps)
            if (!isOutside)
                solidSpans.AddSpan(columnIndex, new(cellZStart, cellZEnd));
        return solidSpans.ToHeightField();

        // Marks a gap as exterior and queues it to spread to its neighbors.
        void MarkOutside(int gapIndex)
        {
            CollectionsMarshal.AsSpan(gaps)[gapIndex].IsOutside = true;
            pendingGapIndices.Enqueue(gapIndex);
        }

        // Splits a polygon at an axis-aligned plane, including boundary vertices
        // on both sides. Based on Recast's dividePoly.
        static (int BelowVertexCount, int AboveVertexCount) DividePolygon(
            ReadOnlySpan<Point3d> polygon,
            Span<Point3d> belowPolygon,
            Span<Point3d> abovePolygon,
            double lineCoordinate,
            Axis3d axis)
        {
            var belowVertexCount = 0;
            var aboveVertexCount = 0;

            // Signed distance from the clipping plane, positive below.
            var previous = polygon[^1];
            var previousDistance = lineCoordinate - previous[axis];
            foreach (var current in polygon)
            {
                var distance = lineCoordinate - current[axis];
                if ((distance >= 0) != (previousDistance >= 0))
                {
                    var fraction = previousDistance / (previousDistance - distance);
                    belowPolygon[belowVertexCount++]
                        = abovePolygon[aboveVertexCount++]
                        = previous + fraction * (current - previous);

                    // Avoids duplicating a vertex already added as an intersection.
                    if (distance > 0)
                        belowPolygon[belowVertexCount++] = current;
                    else if (distance < 0)
                        abovePolygon[aboveVertexCount++] = current;
                }
                else
                {
                    if (distance >= 0)
                        belowPolygon[belowVertexCount++] = current;
                    if (distance <= 0)
                        abovePolygon[aboveVertexCount++] = current;
                }
                (previous, previousDistance) = (current, distance);
            }
            return (belowVertexCount, aboveVertexCount);
        }

        static void Swap(ref Span<Point3d> first, ref Span<Point3d> second)
        {
            var temporary = first;
            first = second;
            second = temporary;
        }
    }

    /// <summary>
    /// Expands the solid by the specified radius within the grid bounds.
    /// </summary>
    /// <param name="radius">The dilation radius, in cell units.</param>
    /// <remarks>
    /// Includes voxels whose centers lie within the radius of a solid voxel center.
    /// Expands spans vertically by the remaining Euclidean distance and merges
    /// overlapping or adjacent spans.
    /// </remarks>
    public HeightField Dilate(double radius)
    {
        // Precomputes horizontal offsets and their corresponding vertical dilation.
        var maxCellOffset = (int)(radius + RadiusTolerance);
        var squaredRadius = radius * radius + RadiusTolerance;
        List<(Point2i Offset, int InflationCellCount)> diskOffsets = [];
        for (var offsetY = -maxCellOffset; offsetY <= maxCellOffset; offsetY++)
            for (var offsetX = -maxCellOffset; offsetX <= maxCellOffset; offsetX++)
            {
                var squaredOffset = offsetX * offsetX + offsetY * offsetY;
                if (squaredOffset <= squaredRadius)
                    diskOffsets.Add((
                        new(offsetX, offsetY),
                        (int)(Math.Sqrt(squaredRadius - squaredOffset)
                            + RadiusTolerance)));
            }

        // Spreads each solid column's spans to its neighbors, skipping empty ones.
        var dilatedSpans = new HeightFieldBuilder(Grid);
        for (var cellY = 0; cellY < Grid.CellCountY; cellY++)
            for (var cellX = 0; cellX < Grid.CellCountX; cellX++)
            {
                var spans = GetSpans(Grid.GetColumnIndex(cellX, cellY));
                if (spans.IsEmpty)
                    continue;

                foreach (var ((offsetX, offsetY), inflationCellCount)
                    in CollectionsMarshal.AsSpan(diskOffsets))
                {
                    var neighborCellX = cellX + offsetX;
                    var neighborCellY = cellY + offsetY;
                    if ((uint)neighborCellX >= (uint)Grid.CellCountX
                        || (uint)neighborCellY >= (uint)Grid.CellCountY)
                        continue;

                    var neighborColumnIndex
                        = Grid.GetColumnIndex(neighborCellX, neighborCellY);
                    foreach (var span in spans)
                        dilatedSpans.AddSpan(
                            neighborColumnIndex,
                            span.Inflate(inflationCellCount, Grid.CellCountZ));
                }
            }
        return dilatedSpans.ToHeightField();
    }

    // Builds a height field from spans in any order. Stores each column's spans in a
    // height-ordered linked list, merging overlaps and adjacent spans. Based on
    // Recast's rcHeightfield.
    private sealed class HeightFieldBuilder(VoxelGrid grid)
    {
        private readonly int[] _headSpanIndices
            = [.. Enumerable.Repeat(-1, grid.ColumnCount)];
        private readonly List<(HeightFieldSpan Span, int NextSpanIndex)> _spans
            = [];

        // Inserts a span in height order, merging overlapping and adjacent spans.
        // Based on Recast's rcAddSpan.
        public void AddSpan(int columnIndex, HeightFieldSpan span)
        {
            var spans = CollectionsMarshal.AsSpan(_spans);
            var previousSpanIndex = -1;
            var mergedSpanIndex = -1;
            var spanIndex = _headSpanIndices[columnIndex];
            while (spanIndex >= 0
                && spans[spanIndex].Span.CellZStart <= span.CellZEnd)
            {
                var (currentSpan, nextSpanIndex) = spans[spanIndex];
                if (currentSpan.CellZEnd < span.CellZStart)
                    previousSpanIndex = spanIndex;
                else
                {
                    span = span.Union(currentSpan);
                    if (mergedSpanIndex < 0)
                        mergedSpanIndex = spanIndex;
                    else
                        spans[mergedSpanIndex].NextSpanIndex = nextSpanIndex;
                }
                spanIndex = nextSpanIndex;
            }

            if (mergedSpanIndex >= 0)
            {
                spans[mergedSpanIndex].Span = span;
                return;
            }

            if (previousSpanIndex < 0)
                _headSpanIndices[columnIndex] = _spans.Count;
            else
                spans[previousSpanIndex].NextSpanIndex = _spans.Count;
            _spans.Add((span, spanIndex));
        }

        public HeightField ToHeightField()
        {
            var firstSpanIndices = new int[grid.ColumnCount + 1];
            List<HeightFieldSpan> packedSpans = [];
            for (var columnIndex = 0; columnIndex < grid.ColumnCount; columnIndex++)
            {
                firstSpanIndices[columnIndex] = packedSpans.Count;
                for (
                    var spanIndex = _headSpanIndices[columnIndex];
                    spanIndex >= 0;
                    spanIndex = _spans[spanIndex].NextSpanIndex)
                    packedSpans.Add(_spans[spanIndex].Span);
            }
            firstSpanIndices[^1] = packedSpans.Count;
            return new(grid, firstSpanIndices, [.. packedSpans]);
        }
    }
}
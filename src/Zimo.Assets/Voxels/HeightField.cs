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

    // Minimum absolute winding number for interior classification.
    // Based on Jacobson et al. (2013, 2016).
    private const double MinInsideWinding = 0.5;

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

    /// <summary>Gets all spans grouped by column.</summary>
    public ReadOnlySpan<HeightFieldSpan> Spans
        => _spans;
    
    /// <summary>Gets the spans of a column in ascending height order.</summary>
    public ReadOnlySpan<HeightFieldSpan> GetSpans(int columnIndex)
        => _spans.AsSpan(
            _firstSpanIndices[columnIndex].._firstSpanIndices[columnIndex + 1]);

    /// <summary>
    /// Tests whether each column with a center inside the index-space footprint
    /// has a span covering <paramref name="cellZRange"/>.
    /// </summary>
    internal bool ContainsPrism(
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
                var spans = GetSpans(grid.GetColumnIndex(cellX, cellY));
                var spanIndex = 0;
                while (spanIndex < spans.Length
                    && !spans[spanIndex].Contains(cellZRange))
                    spanIndex++;
                if (spanIndex == spans.Length)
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
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="mesh"/> has no vertices, or <paramref name="cellSize"/>
    /// is not positive.
    /// </exception>
    /// <remarks>
    /// Clips triangles to columns and marks their full height ranges. Then, Fills
    /// gaps disconnected from the exterior or classified as interior by winding tests.
    /// Uses vertical crossings when balanced, otherwise generalized winding numbers. 
    /// Based on Recast's rasterizeTri and Jacobson et al. (2013).
    /// </remarks>
    public static HeightField CreateFromMesh(TriangleMesh mesh, double cellSize)
    {
        ArgumentOutOfRangeException.ThrowIfZero(
            mesh.Vertices.Length,
            nameof(mesh));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(cellSize);

        var grid = VoxelGrid.CreateEnclosing(
            mesh.Vertices,
            cellSize,
            BorderCellCount);
        var columnCount = grid.ColumnCount;
        var surfaceSpans = CreateBuilder(grid);

        // Per-column linked lists of vertical centerline crossings.
        int[] headCrossingIndices = [.. Enumerable.Repeat(-1, columnCount)];
        List<(double Z, int Facing)> crossings = [];
        List<int> nextCrossingIndices = [];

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
            var triangle = mesh.GetTriangle(triangleIndex);
            (remainingPolygon[0], remainingPolygon[1], remainingPolygon[2])
                = triangle;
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

                    // The clipped polygon intersects every cell in its height range.
                    var columnIndex = grid.GetColumnIndex(cellX, cellY);
                    var (columnMinZ, columnMaxZ) = Point3d.ComputeMinMax(
                        columnPolygon[..columnVertexCount],
                        Axis3d.Z);
                    surfaceSpans.AddSpan(
                        columnIndex,
                        new(
                            grid.GetCellZ(columnMinZ),
                            grid.GetCellZ(columnMaxZ) + 1));
                    AddCenterLineCrossing(
                        columnIndex,
                        triangle,
                        grid.GetColumnCenter(cellX, cellY));
                }
            }
        }
        var surface = surfaceSpans.ToHeightField();

        // Collects gaps in ascending height order, marking those open to the top 
        // or bottom of the grid as exterior.
        var firstGapIndices = new int[columnCount + 1];
        List<(int CellZStart, int CellZEnd, bool IsOutside)> gaps = [];
        for (var columnIndex = 0; columnIndex < columnCount; columnIndex++)
        {
            firstGapIndices[columnIndex] = gaps.Count;
            var gapCellZStart = 0;
            foreach (var span in surface.GetSpans(columnIndex))
            {
                if (span.CellZStart > gapCellZStart)
                    gaps.Add((gapCellZStart, span.CellZStart, gapCellZStart == 0));
                gapCellZStart = span.CellZEnd;
            }
            if (gapCellZStart < grid.CellCountZ)
                gaps.Add((gapCellZStart, grid.CellCountZ, true));
        }
        firstGapIndices[columnCount] = gaps.Count;

        // Flood fills exterior gaps through vertically overlapping neighbors.
        Queue<int> pendingGapIndices = new();
        for (var gapIndex = 0; gapIndex < gaps.Count; gapIndex++)
            if (gaps[gapIndex].IsOutside)
                pendingGapIndices.Enqueue(gapIndex);
        var gapColumnIndices = new int[gaps.Count];
        for (var columnIndex = 0; columnIndex < columnCount; columnIndex++)
            for (
                var gapIndex = firstGapIndices[columnIndex];
                gapIndex < firstGapIndices[columnIndex + 1];
                gapIndex++)
                gapColumnIndices[gapIndex] = columnIndex;
        while (pendingGapIndices.TryDequeue(out var gapIndex))
        {
            var columnIndex = gapColumnIndices[gapIndex];
            var (cellX, cellY) = grid.GetColumn(columnIndex);
            if (cellX > 0)
                SpreadOutside(columnIndex - 1, gapIndex);
            if (cellX < grid.CellCountX - 1)
                SpreadOutside(columnIndex + 1, gapIndex);
            if (cellY > 0)
                SpreadOutside(columnIndex - grid.CellCountX, gapIndex);
            if (cellY < grid.CellCountY - 1)
                SpreadOutside(columnIndex + grid.CellCountX, gapIndex);
        }

        // Fills interior gaps and merges adjacent spans.
        FastWindingNumber? windingNumber = null;
        var filledSpans = CreateBuilder(grid);
        List<(double Z, int Facing)> columnCrossings = [];
        for (var columnIndex = 0; columnIndex < columnCount; columnIndex++)
        {
            columnCrossings.Clear();
            var facingSum = 0;
            for (
                var crossingIndex = headCrossingIndices[columnIndex];
                crossingIndex >= 0;
                crossingIndex = nextCrossingIndices[crossingIndex])
            {
                columnCrossings.Add(crossings[crossingIndex]);
                facingSum += crossings[crossingIndex].Facing;
            }
            var areCrossingsBalanced
                = columnCrossings.Count % 2 == 0 && facingSum == 0;

            var spans = surface.GetSpans(columnIndex);
            var gapIndex = firstGapIndices[columnIndex];
            for (var spanIndex = 0; spanIndex < spans.Length; spanIndex++)
            {
                var span = spans[spanIndex];
                if (spanIndex == 0)
                {
                    filledSpans.AddSpan(columnIndex, span);
                    continue;
                }

                // Locates the gap between consecutive spans.
                while (gaps[gapIndex].CellZEnd != span.CellZStart)
                    gapIndex++;
                var gapCellZStart = gaps[gapIndex].CellZStart;
                var isFilled = !gaps[gapIndex].IsOutside;
                var gapMinZ = grid.GetCellMinZ(gapCellZStart);
                if (!isFilled && areCrossingsBalanced)
                {
                    var crossingWinding = 0;
                    foreach (var (z, facing) in columnCrossings)
                        if (z < gapMinZ)
                            crossingWinding += facing;
                    isFilled = crossingWinding != 0;
                }
                else if (!isFilled)
                {
                    // Uses generalized winding numbers for unbalanced crossings.
                    windingNumber ??= new(mesh);
                    var gapMaxZ = grid.GetCellMinZ(span.CellZStart);
                    var middleZ = (gapMinZ + gapMaxZ) / 2;
                    var (cellX, cellY) = grid.GetColumn(columnIndex);
                    var (centerX, centerY) = grid.GetColumnCenter(cellX, cellY);
                    isFilled = Math.Abs(windingNumber.Compute(
                        new(centerX, centerY, middleZ)))
                        >= MinInsideWinding;
                }

                // Fills the gap by extending the next span to merge 
                // with the preceding span.
                filledSpans.AddSpan(
                    columnIndex,
                    isFilled
                        ? span with { CellZStart = gapCellZStart }
                        : span);
            }
        }
        return filledSpans.ToHeightField();

        // Records the height and orientation of a vertical centerline crossing.
        // Resolves shared-edge ties using an infinitesimal (e, e^2) offset. Based on
        // Edelsbrunner and Mucke's Simulation of Simplicity.
        void AddCenterLineCrossing(
            int columnIndex,
            in Triangle3d triangle,
            Point2d columnCenter)
        {
            var (a, b, c) = triangle;
            var edgeAB = Point2d.Cross(a.ToPoint2d(), b.ToPoint2d(), columnCenter);
            var edgeBC = Point2d.Cross(b.ToPoint2d(), c.ToPoint2d(), columnCenter);
            var edgeCA = Point2d.Cross(c.ToPoint2d(), a.ToPoint2d(), columnCenter);
            var area = edgeAB + edgeBC + edgeCA;
            var side = GetSide(edgeAB, a, b);
            if (area == 0
                || side != GetSide(edgeBC, b, c)
                || side != GetSide(edgeCA, c, a))
                return;

            // Interpolates the crossing height using barycentric weights.
            var z = (edgeBC * a.Z + edgeCA * b.Z + edgeAB * c.Z) / area;
            crossings.Add((z, Math.Sign(area)));
            nextCrossingIndices.Add(headCrossingIndices[columnIndex]);
            headCrossingIndices[columnIndex] = crossings.Count - 1;

            static int GetSide(double edge, Point3d start, Point3d end)
                => edge != 0 ? Math.Sign(edge)
                    : end.Y != start.Y ? -Math.Sign(end.Y - start.Y)
                    : Math.Sign(end.X - start.X);
        }

        // Marks vertically overlapping gaps in the neighboring column as exterior.
        void SpreadOutside(int neighborColumnIndex, int gapIndex)
        {
            for (
                var neighborGapIndex = firstGapIndices[neighborColumnIndex];
                neighborGapIndex < firstGapIndices[neighborColumnIndex + 1];
                neighborGapIndex++)
            {
                ref var neighborGap
                    = ref CollectionsMarshal.AsSpan(gaps)[neighborGapIndex];
                if (!neighborGap.IsOutside
                    && neighborGap.CellZStart < gaps[gapIndex].CellZEnd
                    && gaps[gapIndex].CellZStart < neighborGap.CellZEnd)
                {
                    neighborGap.IsOutside = true;
                    pendingGapIndices.Enqueue(neighborGapIndex);
                }
            }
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
        ArgumentOutOfRangeException.ThrowIfNegative(radius);

        // Precomputes horizontal offsets and their corresponding vertical dilation.
        var maxCellOffset = (int)(radius + RadiusTolerance);
        var squaredRadius = radius * radius + RadiusTolerance;
        List<(Point2i Offset, int CellZWidening)> diskOffsets = [];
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

        var dilatedSpans = CreateBuilder(Grid);
        for (var cellY = 0; cellY < Grid.CellCountY; cellY++)
            for (var cellX = 0; cellX < Grid.CellCountX; cellX++)
            {
                var columnIndex = Grid.GetColumnIndex(cellX, cellY);
                foreach (var ((offsetX, offsetY), cellZWidening) in diskOffsets)
                {
                    var neighborCellX = cellX + offsetX;
                    var neighborCellY = cellY + offsetY;
                    if ((uint)neighborCellX >= (uint)Grid.CellCountX
                        || (uint)neighborCellY >= (uint)Grid.CellCountY)
                        continue;

                    foreach (var span in GetSpans(
                        Grid.GetColumnIndex(neighborCellX, neighborCellY)))
                        dilatedSpans.AddSpan(
                            columnIndex,
                            span.Inflate(cellZWidening, Grid.CellCountZ));
                }
            }
        return dilatedSpans.ToHeightField();
    }

    // Based on .NET's ImmutableArray.CreateBuilder.
    private static HeightFieldBuilder CreateBuilder(VoxelGrid grid)
        => new(grid);

    // Builds a height field from spans in any order. Stores each column's spans in a
    // height-ordered linked list, merging overlaps and adjacent spans. Based on
    // Recast's rcHeightfield.
    private sealed class HeightFieldBuilder(VoxelGrid grid)
    {
        private readonly int[] _headSpanIndices
            = [.. Enumerable.Repeat(-1, grid.ColumnCount)];
        private readonly List<HeightFieldSpan> _spans = [];
        private readonly List<int> _nextSpanIndices = [];

        // Inserts a span in height order, merging overlapping and adjacent spans.
        // Based on Recast's rcAddSpan.
        public void AddSpan(int columnIndex, HeightFieldSpan span)
        {
            var previousSpanIndex = -1;
            var mergedSpanIndex = -1;
            var spanIndex = _headSpanIndices[columnIndex];
            while (spanIndex >= 0 && _spans[spanIndex].CellZStart <= span.CellZEnd)
            {
                var nextSpanIndex = _nextSpanIndices[spanIndex];
                if (_spans[spanIndex].CellZEnd < span.CellZStart)
                    previousSpanIndex = spanIndex;
                else
                {
                    span = span.Union(_spans[spanIndex]);
                    if (mergedSpanIndex < 0)
                        mergedSpanIndex = spanIndex;
                    else
                        _nextSpanIndices[mergedSpanIndex] = nextSpanIndex;
                }
                spanIndex = nextSpanIndex;
            }

            if (mergedSpanIndex >= 0)
            {
                _spans[mergedSpanIndex] = span;
                return;
            }

            _spans.Add(span);
            _nextSpanIndices.Add(spanIndex);
            if (previousSpanIndex < 0)
                _headSpanIndices[columnIndex] = _spans.Count - 1;
            else
                _nextSpanIndices[previousSpanIndex] = _spans.Count - 1;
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
                    spanIndex = _nextSpanIndices[spanIndex])
                    packedSpans.Add(_spans[spanIndex]);
            }
            firstSpanIndices[^1] = packedSpans.Count;
            return new(grid, firstSpanIndices, [.. packedSpans]);
        }
    }
}
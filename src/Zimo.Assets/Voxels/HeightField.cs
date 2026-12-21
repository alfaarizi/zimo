using System.Runtime.InteropServices;
using Zimo.Core.Geometry;
using Zimo.Core.Numerics;

namespace Zimo.Assets.Voxels;

/// <summary>
/// Represents a voxelized solid as vertical spans on a 2D grid.
/// </summary>
/// <remarks>
/// Each grid cell stores disjoint solid spans in ascending height order. Height is
/// measured as -Z, positive upward. Based on Recast's rcHeightfield and
/// rcCompactHeightfield span storage.
/// </remarks>
internal sealed class HeightField
{
    // Maximum vertices of a triangle clipped to one grid cell.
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

    /// <summary>Gets all spans grouped by grid cell.</summary>
    public ReadOnlySpan<HeightFieldSpan> Spans
        => _spans;
    
    /// <summary>Gets the spans of a cell in ascending height order.</summary>
    public ReadOnlySpan<HeightFieldSpan> GetSpans(int cellIndex)
        => _spans.AsSpan(
            _firstSpanIndices[cellIndex].._firstSpanIndices[cellIndex + 1]);

    /// <summary>
    /// Tests whether each grid cell with a center inside the index-space footprint
    /// has a span covering the full layer range.
    /// </summary>
    internal bool ContainsPrism(
        ReadOnlySpan<Point2d> footprint,
        int layerStart,
        int layerEnd)
    {
        var grid = Grid;
        var (cellYStart, cellYEnd) = grid.GetCellYRangeInside(footprint);
        for (var cellY = cellYStart; cellY < cellYEnd; cellY++)
        {
            var (cellXStart, cellXEnd) = grid.GetCellXRangeInside(footprint, cellY);
            for (var cellX = cellXStart; cellX < cellXEnd; cellX++)
            {
                var cellIndex = grid.GetCellIndex(cellX, cellY);
                var isCovered = false;
                for (
                    var spanIndex = _firstSpanIndices[cellIndex];
                    spanIndex < _firstSpanIndices[cellIndex + 1] && !isCovered;
                    spanIndex++)
                    isCovered = _spans[spanIndex].Contains(layerStart, layerEnd);
                if (!isCovered)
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
    /// Clips triangles to grid cells and marks their full height ranges. Then, Fills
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
        var cellCount = grid.CellCount;
        var surfaceSpans = CreateBuilder(grid);

        // Per-cell linked lists of vertical centerline crossings.
        var headCrossingIndices = new int[cellCount];
        Array.Fill(headCrossingIndices, -1);
        List<(double Height, int Facing)> crossings = [];
        List<int> nextCrossingIndices = [];

        // Reusable clipping buffers, swapped instead of copied.
        Span<Point3d> remainingPolygon = stackalloc Point3d[MaxClippedVertexCount];
        Span<Point3d> rowPolygon = stackalloc Point3d[MaxClippedVertexCount];
        Span<Point3d> cellPolygon = stackalloc Point3d[MaxClippedVertexCount];
        Span<Point3d> scratchPolygon = stackalloc Point3d[MaxClippedVertexCount];

        for (
            var triangleIndex = 0;
            triangleIndex < mesh.TriangleCount;
            triangleIndex++)
        {
            var triangle = mesh.GetTriangle(triangleIndex);
            var (a, b, c) = triangle;
            var (triangleMinX, triangleMaxX) = ComputeMinMax(a.X, b.X, c.X);
            var (triangleMinY, triangleMaxY) = ComputeMinMax(a.Y, b.Y, c.Y);
            var firstCellX = grid.GetCellX(triangleMinX);
            var lastCellX = grid.GetCellX(triangleMaxX);
            var firstCellY = grid.GetCellY(triangleMinY);
            var lastCellY = grid.GetCellY(triangleMaxY);
            remainingPolygon[0] = a;
            remainingPolygon[1] = b;
            remainingPolygon[2] = c;
            var remainingVertexCount = 3;

            for (var cellY = firstCellY; cellY <= lastCellY; cellY++)
            {
                // Uses the remaining polygon directly for the final row and cell.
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
                    var cellVertexCount = rowVertexCount;
                    if (cellX < rowLastCellX)
                    {
                        var gridLineX = grid.Origin.X + (cellX + 1) * cellSize;
                        (cellVertexCount, rowVertexCount) = DividePolygon(
                            rowPolygon[..rowVertexCount],
                            cellPolygon,
                            scratchPolygon,
                            gridLineX,
                            Axis3d.X);
                        Swap(ref rowPolygon, ref scratchPolygon);
                    }
                    else
                    {
                        Swap(ref cellPolygon, ref rowPolygon);
                    }

                    if (cellVertexCount == 0)
                        continue;

                    // The clipped polygon intersects every layer in its height range.
                    var cellIndex = grid.GetCellIndex(cellX, cellY);
                    var (cellMinZ, cellMaxZ) = Point3d.ComputeMinMax(
                        cellPolygon[..cellVertexCount],
                        Axis3d.Z);
                    surfaceSpans.AddSpan(
                        cellIndex,
                        new(
                            grid.GetLayerIndex(-cellMaxZ),
                            grid.GetLayerIndex(-cellMinZ) + 1));
                    AddCenterLineCrossing(
                        cellIndex,
                        triangle,
                        grid.GetCellCenter(cellX, cellY));
                }
            }
        }
        var surface = surfaceSpans.ToHeightField();

        // Collects gaps in ascending height order, marking those open to the top 
        // or bottom of the grid as exterior.
        var firstGapIndices = new int[cellCount + 1];
        List<(int LayerStart, int LayerEnd, bool IsOutside)> gaps = [];
        for (var cellIndex = 0; cellIndex < cellCount; cellIndex++)
        {
            firstGapIndices[cellIndex] = gaps.Count;
            var gapLayerStart = 0;
            foreach (var span in surface.GetSpans(cellIndex))
            {
                if (span.LayerStart > gapLayerStart)
                    gaps.Add((gapLayerStart, span.LayerStart, gapLayerStart == 0));
                gapLayerStart = span.LayerEnd;
            }
            if (gapLayerStart < grid.LayerCount)
                gaps.Add((gapLayerStart, grid.LayerCount, true));
        }
        firstGapIndices[cellCount] = gaps.Count;

        // Flood fills exterior gaps through vertically overlapping neighbors.
        Queue<int> pendingGapIndices = new();
        for (var gapIndex = 0; gapIndex < gaps.Count; gapIndex++)
            if (gaps[gapIndex].IsOutside)
                pendingGapIndices.Enqueue(gapIndex);
        var gapCellIndices = new int[gaps.Count];
        for (var cellIndex = 0; cellIndex < cellCount; cellIndex++)
            for (
                var gapIndex = firstGapIndices[cellIndex];
                gapIndex < firstGapIndices[cellIndex + 1];
                gapIndex++)
                gapCellIndices[gapIndex] = cellIndex;
        while (pendingGapIndices.TryDequeue(out var gapIndex))
        {
            var cellIndex = gapCellIndices[gapIndex];
            var cellX = cellIndex % grid.CellCountX;
            var cellY = cellIndex / grid.CellCountX;
            if (cellX > 0)
                SpreadOutside(cellIndex - 1, gapIndex);
            if (cellX < grid.CellCountX - 1)
                SpreadOutside(cellIndex + 1, gapIndex);
            if (cellY > 0)
                SpreadOutside(cellIndex - grid.CellCountX, gapIndex);
            if (cellY < grid.CellCountY - 1)
                SpreadOutside(cellIndex + grid.CellCountX, gapIndex);
        }

        // Fills interior gaps and merges adjacent spans.
        FastWindingNumber? windingNumber = null;
        var filledSpans = CreateBuilder(grid);
        List<(double Height, int Facing)> cellCrossings = [];
        for (var cellIndex = 0; cellIndex < cellCount; cellIndex++)
        {
            cellCrossings.Clear();
            var facingSum = 0;
            for (
                var crossingIndex = headCrossingIndices[cellIndex];
                crossingIndex >= 0;
                crossingIndex = nextCrossingIndices[crossingIndex])
            {
                cellCrossings.Add(crossings[crossingIndex]);
                facingSum += crossings[crossingIndex].Facing;
            }
            cellCrossings.Sort();
            var areCrossingsBalanced
                = cellCrossings.Count % 2 == 0 && facingSum == 0;

            var spans = surface.GetSpans(cellIndex);
            var gapIndex = firstGapIndices[cellIndex];
            for (var spanIndex = 0; spanIndex < spans.Length; spanIndex++)
            {
                var span = spans[spanIndex];
                if (spanIndex == 0)
                {
                    filledSpans.AddSpan(cellIndex, span);
                    continue;
                }

                // Locates the gap between consecutive spans.
                while (gaps[gapIndex].LayerEnd != span.LayerStart)
                    gapIndex++;
                var gapLayerStart = gaps[gapIndex].LayerStart;
                var isFilled = !gaps[gapIndex].IsOutside;
                var gapBottomHeight = grid.GetLayerBottomHeight(gapLayerStart);
                if (!isFilled && areCrossingsBalanced)
                {
                    var crossingWinding = 0;
                    foreach (var (height, facing) in cellCrossings)
                        if (height < gapBottomHeight)
                            crossingWinding += facing;
                    isFilled = crossingWinding != 0;
                }
                else if (!isFilled)
                {
                    // Uses generalized winding numbers for unbalanced crossings.
                    windingNumber ??= new(mesh);
                    var gapTopHeight = grid.GetLayerBottomHeight(span.LayerStart);
                    var middleHeight = (gapBottomHeight + gapTopHeight) / 2;
                    var (centerX, centerY) = grid.GetCellCenter(
                        cellIndex % grid.CellCountX,
                        cellIndex / grid.CellCountX);
                    isFilled = Math.Abs(windingNumber.Compute(
                        new(centerX, centerY, -middleHeight)))
                        >= MinInsideWinding;
                }

                // Fills the gap by extending the next span to merge 
                // with the preceding span.
                filledSpans.AddSpan(
                    cellIndex,
                    isFilled
                        ? span with { LayerStart = gapLayerStart }
                        : span);
            }
        }
        return filledSpans.ToHeightField();

        // Records the height and orientation of a vertical centerline crossing.
        // Resolves shared-edge ties using an infinitesimal (e, e^2) offset. Based on
        // Edelsbrunner and Mucke's Simulation of Simplicity.
        void AddCenterLineCrossing(
            int cellIndex,
            in Triangle3d triangle,
            Point2d cellCenter)
        {
            var (a, b, c) = triangle;
            var edgeAB = Point2d.Cross(a.ToPoint2d(), b.ToPoint2d(), cellCenter);
            var edgeBC = Point2d.Cross(b.ToPoint2d(), c.ToPoint2d(), cellCenter);
            var edgeCA = Point2d.Cross(c.ToPoint2d(), a.ToPoint2d(), cellCenter);
            var area = edgeAB + edgeBC + edgeCA;
            var side = GetSide(edgeAB, a, b);
            if (area == 0
                || side != GetSide(edgeBC, b, c)
                || side != GetSide(edgeCA, c, a))
                return;

            // Interpolates the crossing height using barycentric weights.
            var z = (edgeBC * a.Z + edgeCA * b.Z + edgeAB * c.Z) / area;
            crossings.Add((-z, Math.Sign(area)));
            nextCrossingIndices.Add(headCrossingIndices[cellIndex]);
            headCrossingIndices[cellIndex] = crossings.Count - 1;

            static int GetSide(double edge, Point3d start, Point3d end)
                => edge != 0 ? Math.Sign(edge)
                    : end.Y != start.Y ? -Math.Sign(end.Y - start.Y)
                    : Math.Sign(end.X - start.X);
        }

        // Marks vertically overlapping gaps in the neighboring cell as exterior.
        void SpreadOutside(int neighborCellIndex, int gapIndex)
        {
            for (
                var neighborGapIndex = firstGapIndices[neighborCellIndex];
                neighborGapIndex < firstGapIndices[neighborCellIndex + 1];
                neighborGapIndex++)
            {
                ref var neighborGap
                    = ref CollectionsMarshal.AsSpan(gaps)[neighborGapIndex];
                if (!neighborGap.IsOutside
                    && neighborGap.LayerStart < gaps[gapIndex].LayerEnd
                    && gaps[gapIndex].LayerStart < neighborGap.LayerEnd)
                {
                    neighborGap.IsOutside = true;
                    pendingGapIndices.Enqueue(neighborGapIndex);
                }
            }
        }

        // Uses native min and max instructions, assuming non-NaN coordinates.
        static (double Min, double Max) ComputeMinMax(
            double a,
            double b,
            double c)
            => (double.MinNative(a, double.MinNative(b, c)),
                double.MaxNative(a, double.MaxNative(b, c)));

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
        List<(Point2i Offset, int LayerWidening)> diskOffsets = [];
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
                var cellIndex = Grid.GetCellIndex(cellX, cellY);
                foreach (var ((offsetX, offsetY), layerWidening) in diskOffsets)
                {
                    var neighborCellX = cellX + offsetX;
                    var neighborCellY = cellY + offsetY;
                    if ((uint)neighborCellX >= (uint)Grid.CellCountX
                        || (uint)neighborCellY >= (uint)Grid.CellCountY)
                        continue;

                    foreach (var span in GetSpans(
                        Grid.GetCellIndex(neighborCellX, neighborCellY)))
                        dilatedSpans.AddSpan(
                            cellIndex,
                            span.Inflate(layerWidening, Grid.LayerCount));
                }
            }
        return dilatedSpans.ToHeightField();
    }

    // Based on .NET's ImmutableArray.CreateBuilder.
    private static HeightFieldBuilder CreateBuilder(VoxelGrid grid)
        => new(grid);

    // Builds a height field from spans in any order. Stores each cell's spans in a
    // height-ordered linked list, merging overlaps and adjacent spans. Based on
    // Recast's rcHeightfield.
    private sealed class HeightFieldBuilder(VoxelGrid grid)
    {
        private readonly int[] _headSpanIndices
            = Enumerable.Repeat(-1, grid.CellCount).ToArray();
        private readonly List<HeightFieldSpan> _spans = [];
        private readonly List<int> _nextSpanIndices = [];

        // Inserts a span in height order, merging overlapping and adjacent spans.
        // Based on Recast's rcAddSpan.
        public void AddSpan(int cellIndex, HeightFieldSpan span)
        {
            var previousSpanIndex = -1;
            var mergedSpanIndex = -1;
            var spanIndex = _headSpanIndices[cellIndex];
            while (spanIndex >= 0 && _spans[spanIndex].LayerStart <= span.LayerEnd)
            {
                var nextSpanIndex = _nextSpanIndices[spanIndex];
                if (_spans[spanIndex].LayerEnd < span.LayerStart)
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
                _headSpanIndices[cellIndex] = _spans.Count - 1;
            else
                _nextSpanIndices[previousSpanIndex] = _spans.Count - 1;
        }

        public HeightField ToHeightField()
        {
            var firstSpanIndices = new int[grid.CellCount + 1];
            List<HeightFieldSpan> packedSpans = [];
            for (var cellIndex = 0; cellIndex < grid.CellCount; cellIndex++)
            {
                firstSpanIndices[cellIndex] = packedSpans.Count;
                for (
                    var spanIndex = _headSpanIndices[cellIndex];
                    spanIndex >= 0;
                    spanIndex = _nextSpanIndices[spanIndex])
                    packedSpans.Add(_spans[spanIndex]);
            }
            firstSpanIndices[^1] = packedSpans.Count;
            return new(grid, firstSpanIndices, [.. packedSpans]);
        }
    }
}
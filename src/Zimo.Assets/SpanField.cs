using Zimo.Core.Numerics;

namespace Zimo.Assets;

/// <summary>
/// Represents a voxelized solid as vertical spans on a 2D grid.
/// This class cannot be inherited.
/// </summary>
/// <remarks>
/// Each grid cell stores disjoint solid spans in ascending height order.
/// Height is measured as -z, positive upward.
/// Based on Recast's rcCompactHeightfield.
/// </remarks>
public sealed class SpanField
{
    // Vertex components in interleaved x, y, z order.
    private const int ComponentsPerVertex = 3;
    private const int X = 0;
    private const int Y = 1;
    private const int Z = 2;

    private const int VerticesPerTriangle = 3;

    // Maximum vertex count of a triangle clipped to a grid cell.
    private const int MaxClippedVertexCount = 7;
    private const int PolygonBufferLength
        = ComponentsPerVertex * MaxClippedVertexCount;

    // Empty border around the mesh for exterior flood filling.
    private const int BorderCellCount = 1;

    // Minimum absolute winding number for interior classification.
    // Based on Jacobson et al. (2013, 2016).
    private const double MinInsideWinding = 0.5;

    // Accounts for rounding in dilation radius calculations.
    private const double RadiusTolerance = 1e-9;

    private readonly int[] _firstSpanIndices;
    private readonly int[] _bottomLayerIndices;
    private readonly int[] _topLayerIndices;

    /// <summary>Gets the minimum XY corner of the grid.</summary>
    public Point2d Origin { get; }

    /// <summary>Gets the minimum grid height, in meters.</summary>
    public double BottomHeight { get; }

    /// <summary>Gets the cell edge length, in meters.</summary>
    public double CellSize { get; }

    /// <summary>Gets the number of columns along the X-axis.</summary>
    public int ColumnCount { get; }

    /// <summary>Gets the number of rows along the Y-axis.</summary>
    public int RowCount { get; }

    /// <summary>Gets the number of vertical layers.</summary>
    public int LayerCount { get; }

    /// <summary>Gets the inclusive bottom layer index of each span.</summary>
    public ReadOnlySpan<int> BottomLayerIndices
        => _bottomLayerIndices;

    /// <summary>Gets the exclusive top layer index of each span.</summary>
    public ReadOnlySpan<int> TopLayerIndices
        => _topLayerIndices;

    private SpanField(
        Point2d origin,
        double bottomHeight,
        double cellSize,
        int columnCount,
        int rowCount,
        int layerCount,
        int[] firstSpanIndices,
        int[] bottomLayerIndices,
        int[] topLayerIndices)
    {
        Origin = origin;
        BottomHeight = bottomHeight;
        CellSize = cellSize;
        ColumnCount = columnCount;
        RowCount = rowCount;
        LayerCount = layerCount;
        _firstSpanIndices = firstSpanIndices;
        _bottomLayerIndices = bottomLayerIndices;
        _topLayerIndices = topLayerIndices;
    }

    /// <summary>Returns the row-major index of the specified cell.</summary>
    public int GetCellIndex(int columnIndex, int rowIndex)
        => rowIndex * ColumnCount + columnIndex;

    /// <summary>
    /// Returns the range of span indices for the specified cell.
    /// </summary>
    public Range GetSpanRange(int cellIndex)
        => _firstSpanIndices[cellIndex].._firstSpanIndices[cellIndex + 1];

    /// <summary>
    /// Rasterizes a triangle mesh into solid spans and fills interior gaps.
    /// </summary>
    /// <param name="positions">Interleaved vertex coordinates in the scene frame.</param>
    /// <param name="indices">The vertex indices, three per triangle.</param>
    /// <param name="cellSize">The cell edge length, in meters.</param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="positions"/> contains no complete vertex, or
    /// <paramref name="cellSize"/> is not positive.
    /// </exception>
    /// <remarks>
    /// Clips triangles to grid cells and marks their full height ranges. Then,
    /// fills gaps disconnected from the exterior (classified as interior)
    /// by winding tests. Uses vertical crossings when balanced, otherwise
    /// generalized winding numbers.
    /// Based on Recast's rasterizeTri and Jacobson et al. (2013).
    /// </remarks>
    public static SpanField Rasterize(
        ReadOnlySpan<double> positions,
        ReadOnlySpan<int> indices,
        double cellSize)
    {
        ArgumentOutOfRangeException.ThrowIfLessThan(
            positions.Length,
            ComponentsPerVertex);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(cellSize);

        var vertexCount = positions.Length / ComponentsPerVertex;
        var (minX, maxX) = ComputeComponentRange(positions, vertexCount, X);
        var (minY, maxY) = ComputeComponentRange(positions, vertexCount, Y);
        var (minZ, maxZ) = ComputeComponentRange(positions, vertexCount, Z);
        // Adds half-cell padding to keep mesh bounds inside the empty border.
        var padding = (BorderCellCount + 0.5) * cellSize;
        var originX = minX - padding;
        var originY = minY - padding;
        var bottomHeight = -maxZ - padding;
        var columnCount = CountCells(maxX - minX);
        var rowCount = CountCells(maxY - minY);
        var layerCount = CountCells(maxZ - minZ);
        var cellCount = columnCount * rowCount;

        // Per-cell linked lists of spans and triangle crossings.
        var headSpanIndices = new int[cellCount];
        var headCrossingIndices = new int[cellCount];
        Array.Fill(headSpanIndices, -1);
        Array.Fill(headCrossingIndices, -1);
        List<int> spanBottoms = [];
        List<int> spanTops = [];
        List<int> nextSpanIndices = [];
        List<double> crossingHeights = [];
        List<int> crossingFacings = [];
        List<int> nextCrossingIndices = [];

        // Reusable clipping buffers, swapped instead of copied.
        Span<double> remainingPolygon = stackalloc double[PolygonBufferLength];
        Span<double> rowPolygon = stackalloc double[PolygonBufferLength];
        Span<double> cellPolygon = stackalloc double[PolygonBufferLength];
        Span<double> scratchPolygon = stackalloc double[PolygonBufferLength];

        var triangleCount = indices.Length / VerticesPerTriangle;
        for (var triangleIndex = 0; triangleIndex < triangleCount; triangleIndex++)
        {
            var triangle = indices.Slice(
                VerticesPerTriangle * triangleIndex,
                VerticesPerTriangle);
            var a = GetVertex(positions, triangle[0]);
            var b = GetVertex(positions, triangle[1]);
            var c = GetVertex(positions, triangle[2]);
            var (triangleMinX, triangleMaxX) = ComputeRange(a[X], b[X], c[X]);
            var (triangleMinY, triangleMaxY) = ComputeRange(a[Y], b[Y], c[Y]);
            var firstColumnIndex = ToGridIndex(triangleMinX, originX, cellSize);
            var lastColumnIndex = ToGridIndex(triangleMaxX, originX, cellSize);
            var firstRowIndex = ToGridIndex(triangleMinY, originY, cellSize);
            var lastRowIndex = ToGridIndex(triangleMaxY, originY, cellSize);

            for (var cornerIndex = 0; cornerIndex < triangle.Length; cornerIndex++)
                CopyVertex(
                    positions,
                    triangle[cornerIndex],
                    remainingPolygon,
                    cornerIndex);
            var remainingVertexCount = VerticesPerTriangle;

            for (var rowIndex = firstRowIndex; rowIndex <= lastRowIndex; rowIndex++)
            {
                // Leaves the final row and cell unsplit.
                var rowVertexCount = remainingVertexCount;
                if (rowIndex < lastRowIndex)
                {
                    var gridLineY = originY + (rowIndex + 1) * cellSize;
                    (rowVertexCount, remainingVertexCount) = DividePolygon(
                        remainingPolygon,
                        remainingVertexCount,
                        rowPolygon,
                        scratchPolygon,
                        gridLineY,
                        Y);
                    Swap(ref remainingPolygon, ref scratchPolygon);
                }
                else
                {
                    Swap(ref rowPolygon, ref remainingPolygon);
                }

                if (rowVertexCount == 0)
                    continue;

                var (rowMinX, rowMaxX)
                    = ComputeComponentRange(rowPolygon, rowVertexCount, X);
                var rowFirstColumnIndex = ToGridIndex(rowMinX, originX, cellSize);
                var rowLastColumnIndex = ToGridIndex(rowMaxX, originX, cellSize);
                for (
                    var columnIndex = rowFirstColumnIndex;
                    columnIndex <= rowLastColumnIndex;
                    columnIndex++)
                {
                    var cellVertexCount = rowVertexCount;
                    if (columnIndex < rowLastColumnIndex)
                    {
                        var gridLineX = originX + (columnIndex + 1) * cellSize;
                        (cellVertexCount, rowVertexCount) = DividePolygon(
                            rowPolygon,
                            rowVertexCount,
                            cellPolygon,
                            scratchPolygon,
                            gridLineX,
                            X);
                        Swap(ref rowPolygon, ref scratchPolygon);
                    }
                    else
                    {
                        Swap(ref cellPolygon, ref rowPolygon);
                    }

                    if (cellVertexCount == 0)
                        continue;

                    // The clipped polygon intersects every layer within 
                    // its height range.
                    var cellIndex = rowIndex * columnCount + columnIndex;
                    var (cellMinZ, cellMaxZ)
                        = ComputeComponentRange(cellPolygon, cellVertexCount, Z);
                    AddSpan(
                        cellIndex,
                        ToLayerIndex(-cellMaxZ),
                        ToLayerIndex(-cellMinZ) + 1);

                    var centerX = originX + (columnIndex + 0.5) * cellSize;
                    var centerY = originY + (rowIndex + 0.5) * cellSize;
                    AddCrossing(cellIndex, a, b, c, centerX, centerY);
                }
            }
        }

        // Collects unoccupied layer ranges in ascending height order.
        var firstGapIndices = new int[cellCount + 1];
        List<int> gapBottoms = [];
        List<int> gapTops = [];
        for (var cellIndex = 0; cellIndex < cellCount; cellIndex++)
        {
            firstGapIndices[cellIndex] = gapBottoms.Count;
            var gapBottom = 0;
            for (
                var spanIndex = headSpanIndices[cellIndex];
                spanIndex >= 0;
                spanIndex = nextSpanIndices[spanIndex])
            {
                if (spanBottoms[spanIndex] > gapBottom)
                {
                    gapBottoms.Add(gapBottom);
                    gapTops.Add(spanBottoms[spanIndex]);
                }
                gapBottom = spanTops[spanIndex];
            }
            if (gapBottom < layerCount)
            {
                gapBottoms.Add(gapBottom);
                gapTops.Add(layerCount);
            }
        }
        firstGapIndices[cellCount] = gapBottoms.Count;

        // Flood fills exterior gaps through vertically overlapping neighbors.
        var isOutside = new bool[gapBottoms.Count];
        Queue<int> queue = new();
        for (var gapIndex = 0; gapIndex < gapBottoms.Count; gapIndex++)
            if (gapBottoms[gapIndex] == 0 || gapTops[gapIndex] == layerCount)
            {
                isOutside[gapIndex] = true;
                queue.Enqueue(gapIndex);
            }
        var gapCellIndices = new int[gapBottoms.Count];
        for (var cellIndex = 0; cellIndex < cellCount; cellIndex++)
            for (
                var gapIndex = firstGapIndices[cellIndex];
                gapIndex < firstGapIndices[cellIndex + 1];
                gapIndex++)
                gapCellIndices[gapIndex] = cellIndex;
        while (queue.TryDequeue(out var gapIndex))
        {
            var cellIndex = gapCellIndices[gapIndex];
            var columnIndex = cellIndex % columnCount;
            var rowIndex = cellIndex / columnCount;
            if (columnIndex > 0)
                SpreadOutside(cellIndex - 1, gapIndex);
            if (columnIndex < columnCount - 1)
                SpreadOutside(cellIndex + 1, gapIndex);
            if (rowIndex > 0)
                SpreadOutside(cellIndex - columnCount, gapIndex);
            if (rowIndex < rowCount - 1)
                SpreadOutside(cellIndex + columnCount, gapIndex);
        }

        // Fills interior gaps and merges adjacent spans.
        WindingNumber? windingNumber = null;
        var firstSpanIndices = new int[cellCount + 1];
        List<int> bottoms = [];
        List<int> tops = [];
        List<(double Height, int Facing)> crossings = [];
        for (var cellIndex = 0; cellIndex < cellCount; cellIndex++)
        {
            firstSpanIndices[cellIndex] = bottoms.Count;
            crossings.Clear();
            var facingSum = 0;
            for (
                var crossingIndex = headCrossingIndices[cellIndex];
                crossingIndex >= 0;
                crossingIndex = nextCrossingIndices[crossingIndex])
            {
                crossings.Add((
                    crossingHeights[crossingIndex],
                    crossingFacings[crossingIndex]));
                facingSum += crossingFacings[crossingIndex];
            }
            crossings.Sort();
            var isClosed = crossings.Count % 2 == 0 && facingSum == 0;

            var gapIndex = firstGapIndices[cellIndex];
            for (
                var spanIndex = headSpanIndices[cellIndex];
                spanIndex >= 0;
                spanIndex = nextSpanIndices[spanIndex])
            {
                var bottom = spanBottoms[spanIndex];
                var top = spanTops[spanIndex];
                if (bottoms.Count == firstSpanIndices[cellIndex])
                {
                    bottoms.Add(bottom);
                    tops.Add(top);
                    continue;
                }

                // Locates the gap between consecutive spans.
                while (gapTops[gapIndex] != bottom)
                    gapIndex++;
                var isFilled = !isOutside[gapIndex];
                var gapBottomHeight = bottomHeight + gapBottoms[gapIndex] * cellSize;
                if (!isFilled && isClosed)
                {
                    var winding = 0;
                    foreach (var (height, facing) in crossings)
                        if (height < gapBottomHeight)
                            winding += facing;
                    isFilled = winding != 0;
                }
                else if (!isFilled)
                {
                    // Uses generalized winding numbers for unbalanced crossings.
                    windingNumber ??= new(positions.ToArray(), indices.ToArray());
                    var gapTopHeight = bottomHeight + bottom * cellSize;
                    var middleHeight = (gapBottomHeight + gapTopHeight) / 2;
                    isFilled = Math.Abs(windingNumber.Compute(
                        originX + (cellIndex % columnCount + 0.5) * cellSize,
                        originY + (cellIndex / columnCount + 0.5) * cellSize,
                        -middleHeight)) >= MinInsideWinding;
                }

                if (isFilled)
                    tops[^1] = top;
                else
                {
                    bottoms.Add(bottom);
                    tops.Add(top);
                }
            }
        }
        firstSpanIndices[cellCount] = bottoms.Count;

        return new(
            new(originX, originY),
            bottomHeight,
            cellSize,
            columnCount,
            rowCount,
            layerCount,
            firstSpanIndices,
            [.. bottoms],
            [.. tops]);

        int CountCells(double extent)
            => (int)Math.Ceiling((extent + 2 * padding) / cellSize);

        int ToLayerIndex(double height)
            => (int)Math.Floor((height - bottomHeight) / cellSize);

        // Inserts a span in height order, merging overlapping and adjacent spans.
        // Based on Recast's rcAddSpan.
        void AddSpan(int cellIndex, int bottom, int top)
        {
            var previousIndex = -1;
            var spanIndex = headSpanIndices[cellIndex];
            while (spanIndex >= 0 && spanBottoms[spanIndex] <= top)
            {
                var nextIndex = nextSpanIndices[spanIndex];
                if (spanTops[spanIndex] < bottom)
                    previousIndex = spanIndex;
                else
                {
                    bottom = Math.Min(bottom, spanBottoms[spanIndex]);
                    top = Math.Max(top, spanTops[spanIndex]);
                    if (previousIndex < 0)
                        headSpanIndices[cellIndex] = nextIndex;
                    else
                        nextSpanIndices[previousIndex] = nextIndex;
                }
                spanIndex = nextIndex;
            }

            spanBottoms.Add(bottom);
            spanTops.Add(top);
            nextSpanIndices.Add(spanIndex);
            if (previousIndex < 0)
                headSpanIndices[cellIndex] = spanBottoms.Count - 1;
            else
                nextSpanIndices[previousIndex] = spanBottoms.Count - 1;
        }

        // Records the height and orientation of a vertical triangle crossing.
        // Resolves shared-edge ties using an infinitesimal (e, e^2) offset.
        // Based on Edelsbrunner and Mucke's Simulation of Simplicity.
        void AddCrossing(
            int cellIndex,
            ReadOnlySpan<double> a,
            ReadOnlySpan<double> b,
            ReadOnlySpan<double> c,
            double x,
            double y)
        {
            var edgeAB = (b[X] - a[X]) * (y - a[Y]) - (b[Y] - a[Y]) * (x - a[X]);
            var edgeBC = (c[X] - b[X]) * (y - b[Y]) - (c[Y] - b[Y]) * (x - b[X]);
            var edgeCA = (a[X] - c[X]) * (y - c[Y]) - (a[Y] - c[Y]) * (x - c[X]);
            var area = edgeAB + edgeBC + edgeCA;
            var side = GetSide(edgeAB, a, b);
            if (area == 0
                || side != GetSide(edgeBC, b, c)
                || side != GetSide(edgeCA, c, a))
                return;

            // Interpolates the crossing height using barycentric weights.
            var z = (edgeBC * a[Z] + edgeCA * b[Z] + edgeAB * c[Z]) / area;
            crossingHeights.Add(-z);
            crossingFacings.Add(Math.Sign(area));
            nextCrossingIndices.Add(headCrossingIndices[cellIndex]);
            headCrossingIndices[cellIndex] = crossingHeights.Count - 1;
        }

        static int GetSide(
            double edge,
            ReadOnlySpan<double> start,
            ReadOnlySpan<double> end)
            => edge != 0 ? Math.Sign(edge)
                : end[Y] != start[Y] ? -Math.Sign(end[Y] - start[Y])
                : Math.Sign(end[X] - start[X]);

        // Marks vertically overlapping gaps in the neighboring cell as exterior.
        void SpreadOutside(int neighborCellIndex, int gapIndex)
        {
            for (
                var neighborGapIndex = firstGapIndices[neighborCellIndex];
                neighborGapIndex < firstGapIndices[neighborCellIndex + 1];
                neighborGapIndex++)
                if (!isOutside[neighborGapIndex]
                    && gapBottoms[neighborGapIndex] < gapTops[gapIndex]
                    && gapBottoms[gapIndex] < gapTops[neighborGapIndex])
                {
                    isOutside[neighborGapIndex] = true;
                    queue.Enqueue(neighborGapIndex);
                }
        }
    }

    /// <summary>
    /// Expands the solid by the specified radius within the grid bounds.
    /// </summary>
    /// <param name="radius">The dilation radius, in cell units.</param>
    /// <remarks>
    /// Includes cells whose centers lie within the radius of a solid cell center.
    /// Expands neighboring spans vertically by the remaining Euclidean distance
    /// and merges overlapping or adjacent spans.
    /// </remarks>
    public SpanField Dilate(double radius)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(radius);

        var reach = (int)(radius + RadiusTolerance);
        var squaredRadius = radius * radius + RadiusTolerance;
        var cellCount = ColumnCount * RowCount;
        var firstSpanIndices = new int[cellCount + 1];
        List<int> bottoms = [];
        List<int> tops = [];
        List<(int Bottom, int Top)> intervals = [];
        for (var rowIndex = 0; rowIndex < RowCount; rowIndex++)
            for (var columnIndex = 0; columnIndex < ColumnCount; columnIndex++)
            {
                var cellIndex = GetCellIndex(columnIndex, rowIndex);
                firstSpanIndices[cellIndex] = bottoms.Count;
                intervals.Clear();
                for (var rowOffset = -reach; rowOffset <= reach; rowOffset++)
                    for (
                        var columnOffset = -reach;
                        columnOffset <= reach;
                        columnOffset++)
                    {
                        var neighborColumnIndex = columnIndex + columnOffset;
                        var neighborRowIndex = rowIndex + rowOffset;
                        var squaredOffset
                            = columnOffset * columnOffset + rowOffset * rowOffset;
                        if (squaredOffset > squaredRadius
                            || (uint)neighborColumnIndex >= (uint)ColumnCount
                            || (uint)neighborRowIndex >= (uint)RowCount)
                            continue;

                        var widening = (int)(
                            Math.Sqrt(squaredRadius - squaredOffset)
                            + RadiusTolerance);
                        var neighborCellIndex
                            = GetCellIndex(neighborColumnIndex, neighborRowIndex);
                        for (
                            var spanIndex = _firstSpanIndices[neighborCellIndex];
                            spanIndex < _firstSpanIndices[neighborCellIndex + 1];
                            spanIndex++)
                        {
                            var bottom = _bottomLayerIndices[spanIndex] - widening;
                            var top = _topLayerIndices[spanIndex] + widening;
                            intervals.Add(
                                (Math.Max(bottom, 0), Math.Min(top, LayerCount)));
                        }
                    }

                intervals.Sort();
                foreach (var (bottom, top) in intervals)
                    if (bottoms.Count > firstSpanIndices[cellIndex]
                        && bottom <= tops[^1])
                        tops[^1] = Math.Max(tops[^1], top);
                    else
                    {
                        bottoms.Add(bottom);
                        tops.Add(top);
                    }
            }
        firstSpanIndices[cellCount] = bottoms.Count;

        return new(
            Origin,
            BottomHeight,
            CellSize,
            ColumnCount,
            RowCount,
            LayerCount,
            firstSpanIndices,
            [.. bottoms],
            [.. tops]);
    }

    // Corrects rounding against the grid boundaries used for polygon clipping.
    private static int ToGridIndex(
        double coordinate,
        double gridOrigin,
        double cellSize)
    {
        var index = (int)((coordinate - gridOrigin) / cellSize);
        return coordinate >= gridOrigin + (index + 1) * cellSize ? index + 1
            : coordinate < gridOrigin + index * cellSize ? index - 1
            : index;
    }

    // Uses native min and max instructions, assuming non-NaN coordinates.
    private static (double Min, double Max) ComputeRange(
        double a,
        double b,
        double c)
        => (double.MinNative(a, double.MinNative(b, c)),
            double.MaxNative(a, double.MaxNative(b, c)));

    private static (double Min, double Max) ComputeComponentRange(
        ReadOnlySpan<double> polygon,
        int vertexCount,
        int component)
    {
        var min = polygon[component];
        var max = min;
        for (var vertexIndex = 1; vertexIndex < vertexCount; vertexIndex++)
        {
            var value = polygon[ComponentsPerVertex * vertexIndex + component];
            min = double.MinNative(min, value);
            max = double.MaxNative(max, value);
        }
        return (min, max);
    }

    // Splits a polygon at an axis-aligned plane, including boundary vertices
    // on both sides. Based on Recast's dividePoly.
    private static (int BelowVertexCount, int AboveVertexCount) DividePolygon(
        ReadOnlySpan<double> polygon,
        int vertexCount,
        Span<double> belowPolygon,
        Span<double> abovePolygon,
        double lineCoordinate,
        int splitComponent)
    {
        var belowVertexCount = 0;
        var aboveVertexCount = 0;

        // Signed distance from the clipping plane, positive below.
        var previousIndex = vertexCount - 1;
        var previousDistance = lineCoordinate
            - polygon[ComponentsPerVertex * previousIndex + splitComponent];
        for (var currentIndex = 0; currentIndex < vertexCount; currentIndex++)
        {
            var distance = lineCoordinate
                - polygon[ComponentsPerVertex * currentIndex + splitComponent];
            if ((distance >= 0) != (previousDistance >= 0))
            {
                // Adds the edge intersection to both polygons.
                var fraction = previousDistance / (previousDistance - distance);
                for (var component = 0; component < ComponentsPerVertex; component++)
                {
                    var startValue
                        = polygon[ComponentsPerVertex * previousIndex + component];
                    var endValue
                        = polygon[ComponentsPerVertex * currentIndex + component];
                    belowPolygon[ComponentsPerVertex * belowVertexCount + component]
                        = abovePolygon[
                            ComponentsPerVertex * aboveVertexCount + component]
                        = startValue + (endValue - startValue) * fraction;
                }
                belowVertexCount++;
                aboveVertexCount++;

                // Avoids duplicating a vertex already added as an intersection.
                if (distance > 0)
                    CopyVertex(
                        polygon,
                        currentIndex,
                        belowPolygon,
                        belowVertexCount++);
                else if (distance < 0)
                    CopyVertex(
                        polygon,
                        currentIndex,
                        abovePolygon,
                        aboveVertexCount++);
            }
            else
            {
                if (distance >= 0)
                    CopyVertex(
                        polygon,
                        currentIndex,
                        belowPolygon,
                        belowVertexCount++);
                if (distance <= 0)
                    CopyVertex(
                        polygon,
                        currentIndex,
                        abovePolygon,
                        aboveVertexCount++);
            }

            previousIndex = currentIndex;
            previousDistance = distance;
        }

        return (belowVertexCount, aboveVertexCount);
    }

    private static ReadOnlySpan<double> GetVertex(
        ReadOnlySpan<double> vertices,
        int vertexIndex)
        => vertices.Slice(ComponentsPerVertex * vertexIndex, ComponentsPerVertex);

    private static void CopyVertex(
        ReadOnlySpan<double> source,
        int sourceIndex,
        Span<double> destination,
        int destinationIndex)
        => GetVertex(source, sourceIndex)
            .CopyTo(destination[(ComponentsPerVertex * destinationIndex)..]);

    private static void Swap(ref Span<double> first, ref Span<double> second)
    {
        var temporary = first;
        first = second;
        second = temporary;
    }
}
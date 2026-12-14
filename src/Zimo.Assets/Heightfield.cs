using Zimo.Core.Numerics;

namespace Zimo.Assets;

/// <summary>
/// Represents a triangle mesh rasterized into a grid of height spans. 
/// This class cannot be inherited.
/// </summary>
/// <remarks>
/// Each cell stores one span, from the lowest to the highest triangle over it, in
/// meters, positive up. An empty cell has its bottom above its top. Based on
/// Recast's rcHeightfield.
/// </remarks>
public sealed class Heightfield
{
    // Vertices are stored as interleaved x, y, z.
    private const int ComponentsPerVertex = 3;
    private const int X = 0;
    private const int Y = 1;
    private const int Z = 2;

    private const int VerticesPerTriangle = 3;

    // The most vertices of a triangle clipped to one cell.
    private const int MaxClippedVertices = 7;
    private const int PolygonBufferLength
        = ComponentsPerVertex * MaxClippedVertices;

    // Padding cells around the mesh, so every index stays in range.
    private const int BorderSize = 1;

    private readonly double[] _bottomHeights;
    private readonly double[] _topHeights;

    /// <summary>Gets the minimum corner of the grid.</summary>
    public Point2d Origin { get; }

    /// <summary>Gets the cell size, in meters.</summary>
    public double CellSize { get; }

    public int ColumnCount { get; }
    public int RowCount { get; }

    /// <summary>Gets the minimum height of each cell, in row-major order.</summary>
    public ReadOnlySpan<double> BottomHeights
        => _bottomHeights;

    /// <summary>Gets the maximum height of each cell, in row-major order.</summary>
    public ReadOnlySpan<double> TopHeights
        => _topHeights;

    private Heightfield(
        Point2d origin,
        double cellSize,
        int columnCount,
        int rowCount)
    {
        Origin = origin;
        CellSize = cellSize;
        ColumnCount = columnCount;
        RowCount = rowCount;

        _bottomHeights = new double[columnCount * rowCount];
        _topHeights = new double[columnCount * rowCount];
        Array.Fill(_bottomHeights, double.PositiveInfinity);
        Array.Fill(_topHeights, double.NegativeInfinity);
    }

    /// <summary>
    /// Returns the row-major index of the cell at a column and row.
    /// </summary>
    public int GetCellIndex(int columnIndex, int rowIndex)
        => rowIndex * ColumnCount + columnIndex;

    public int GetColumnIndex(int cellIndex)
        => cellIndex % ColumnCount;

    public int GetRowIndex(int cellIndex)
        => cellIndex / ColumnCount;

    public bool IsOccupied(int cellIndex)
        => _bottomHeights[cellIndex] <= _topHeights[cellIndex];

    /// <summary>Rasterizes a triangle mesh into a heightfield.</summary>
    /// <param name="positions">
    /// The vertices, as interleaved x, y, z in the scene frame.
    /// </param>
    /// <param name="indices">The vertex indices, three per triangle.</param>
    /// <param name="cellSize">The cell size, in meters.</param>
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="positions"/> contains no complete vertex, or
    /// <paramref name="cellSize"/> is not positive.
    /// </exception>
    /// <remarks>
    /// Uses conservative rasterization. Each triangle is clipped into rows, then
    /// cells, only on grid lines that cross the triangle. Each covered cell costs
    /// O(1). Based on Recast's rasterizeTri.
    /// </remarks>
    public static Heightfield Rasterize(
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
        var heightfield = new Heightfield(
            new(minX - BorderSize * cellSize, minY - BorderSize * cellSize),
            cellSize,
            (int)((maxX - minX) / cellSize) + 1 + 2 * BorderSize,
            (int)((maxY - minY) / cellSize) + 1 + 2 * BorderSize);
        var (originX, originY) = heightfield.Origin;

        // Clipping buffers, swapped instead of copied.
        Span<double> remainingPolygon = stackalloc double[PolygonBufferLength];
        Span<double> rowPolygon = stackalloc double[PolygonBufferLength];
        Span<double> cellPolygon = stackalloc double[PolygonBufferLength];
        Span<double> scratchPolygon = stackalloc double[PolygonBufferLength];

        var triangleCount = indices.Length / VerticesPerTriangle;
        for (var triangleIndex = 0; triangleIndex < triangleCount; triangleIndex++)
        {
            // Bounds come straight from the three vertices.
            // Only a triangle over several cells is copied to clip.
            var triangle = indices.Slice(
                VerticesPerTriangle * triangleIndex,
                VerticesPerTriangle);
            var a = GetVertex(positions, triangle[0]);
            var b = GetVertex(positions, triangle[1]);
            var c = GetVertex(positions, triangle[2]);
            var (triangleMinX, triangleMaxX) = ComputeRange(a[X], b[X], c[X]);
            var (triangleMinY, triangleMaxY) = ComputeRange(a[Y], b[Y], c[Y]);
            var firstColumnIndex = heightfield.ToGridIndex(triangleMinX, originX);
            var lastColumnIndex = heightfield.ToGridIndex(triangleMaxX, originX);
            var firstRowIndex = heightfield.ToGridIndex(triangleMinY, originY);
            var lastRowIndex = heightfield.ToGridIndex(triangleMaxY, originY);

            if (firstColumnIndex == lastColumnIndex && firstRowIndex == lastRowIndex)
            {
                var (minZ, maxZ) = ComputeRange(a[Z], b[Z], c[Z]);
                heightfield.MergeSpan(
                    heightfield.GetCellIndex(firstColumnIndex, firstRowIndex),
                    minZ,
                    maxZ);
                continue;
            }

            for (var cornerIndex = 0; cornerIndex < triangle.Length; cornerIndex++)
                CopyVertex(
                    positions,
                    triangle[cornerIndex],
                    remainingPolygon,
                    cornerIndex);
            var remainingVertexCount = VerticesPerTriangle;

            for (var rowIndex = firstRowIndex; rowIndex <= lastRowIndex; rowIndex++)
            {
                // The last row, and the last cell of each row, take the remainder
                // unsplit. Only grid lines that cross the triangle split it.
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
                var rowFirstColumnIndex = heightfield.ToGridIndex(rowMinX, originX);
                var rowLastColumnIndex = heightfield.ToGridIndex(rowMaxX, originX);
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

                    var (minZ, maxZ)
                        = ComputeComponentRange(cellPolygon, cellVertexCount, Z);
                    heightfield.MergeSpan(
                        heightfield.GetCellIndex(columnIndex, rowIndex),
                        minZ,
                        maxZ);
                }
            }
        }

        return heightfield;
    }

    // Tests against the same grid lines as DividePolygon, so both agree exactly.
    private int ToGridIndex(double coordinate, double gridOrigin)
    {
        var index = (int)((coordinate - gridOrigin) / CellSize);
        return coordinate >= gridOrigin + (index + 1) * CellSize ? index + 1
            : coordinate < gridOrigin + index * CellSize ? index - 1
            : index;
    }

    // Heights are -z, as Z points down. This and the range helpers below use
    // native min and max, one instruction each, as positions hold no NaN.
    private void MergeSpan(int cellIndex, double minZ, double maxZ)
    {
        _bottomHeights[cellIndex]
            = double.MinNative(_bottomHeights[cellIndex], -maxZ);
        _topHeights[cellIndex] = double.MaxNative(_topHeights[cellIndex], -minZ);
    }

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

    // Splits a polygon at an axis-aligned line. Vertices on the line go to both
    // sides. Based on Recast's dividePoly.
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

        // Signed distance of each vertex below the line, negative above.
        var previousIndex = vertexCount - 1;
        var previousDistance = lineCoordinate
            - polygon[ComponentsPerVertex * previousIndex + splitComponent];
        for (var currentIndex = 0; currentIndex < vertexCount; currentIndex++)
        {
            var distance = lineCoordinate
                - polygon[ComponentsPerVertex * currentIndex + splitComponent];
            if ((distance >= 0) != (previousDistance >= 0))
            {
                // The edge crosses the line, so the crossing point goes to both
                // polygons.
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

                // A vertex on the line is the intersection just added.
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
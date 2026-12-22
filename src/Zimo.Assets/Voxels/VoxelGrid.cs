using Zimo.Core.Numerics;

namespace Zimo.Assets.Voxels;

/// <summary>Represents a regular grid of cubic voxels.</summary>
/// <param name="Origin">The minimum corner of the grid, in meters.</param>
/// <param name="CellSize">The cell edge length, in meters.</param>
/// <param name="CellCountX">The number of cells along the X-axis.</param>
/// <param name="CellCountY">The number of cells along the Y-axis.</param>
/// <param name="CellCountZ">The number of cells along the Z-axis.</param>
/// <remarks>
/// A cell is one voxel, a column is the cells at one X and Y, and a row is the
/// columns at one Y. Index space measures in cell units from the grid origin.
/// Based on Open3D's VoxelGrid, OpenVDB's index space, Nav2's Costmap2D, and
/// Recast's cell columns.
/// </remarks>
internal readonly record struct VoxelGrid(
    Point3d Origin,
    double CellSize,
    int CellCountX,
    int CellCountY,
    int CellCountZ)
{
    // Rows and columns seen from above, and a column seen from the side:
    //
    //   Y                                    Z
    //      +----+----+----+----+                +----+
    //   2  |    |    |    |    |             3  |    |
    //      +----+----+----+----+                +----+
    //   1  | -- | -- | ## | -- |  row 1      2  | ## |  span (CellZStart 1,
    //      +----+----+----+----+                +----+  CellZEnd 3)
    //   0  |    |    |    |    |             1  | ## |
    //      +----+----+----+----+  X             +----+
    //        0    1    2    3                0  |    |
    //                                           +----+
    //      ## column (2, 1)                     column (2, 1)

    // Tolerance for column centers on footprint edges, in cell units.
    private const double EdgeTolerance = 1e-9;

    public int ColumnCount
        => CellCountX * CellCountY;

    /// <summary>Creates a grid enclosing the points with an empty border.</summary>
    /// <param name="points">The points, in meters.</param>
    /// <param name="cellSize">The cell edge length, in meters.</param>
    /// <param name="borderCellCount">The empty cells around the points.</param>
    public static VoxelGrid CreateEnclosing(
        ReadOnlySpan<Point3d> points,
        double cellSize,
        int borderCellCount)
    {
        var (minX, maxX) = Point3d.ComputeMinMax(points, Axis3d.X);
        var (minY, maxY) = Point3d.ComputeMinMax(points, Axis3d.Y);
        var (minZ, maxZ) = Point3d.ComputeMinMax(points, Axis3d.Z);
        // Adds half-cell padding to keep the points inside the empty border.
        var padding = (borderCellCount + 0.5) * cellSize;
        return new(
            new(minX - padding, minY - padding, minZ - padding),
            cellSize,
            CountCells(maxX - minX),
            CountCells(maxY - minY),
            CountCells(maxZ - minZ));

        int CountCells(double extent)
            => (int)Math.Ceiling((extent + 2 * padding) / cellSize);
    }

    /// <summary>Returns the row-major index of the specified column.</summary>
    public int GetColumnIndex(int cellX, int cellY)
        => cellY * CellCountX + cellX;

    /// <summary>Returns the column at a row-major index.</summary>
    /// <remarks>Based on Nav2's Costmap2D::indexToCells.</remarks>
    public Point2i GetColumn(int columnIndex)
    {
        var (cellY, cellX) = Math.DivRem(columnIndex, CellCountX);
        return new(cellX, cellY);
    }

    /// <summary>Returns the X index of a world coordinate in meters.</summary>
    public int GetCellX(double x)
        => GetGridIndex(x, Origin.X);

    /// <summary>Returns the Y index of a world coordinate in meters.</summary>
    public int GetCellY(double y)
        => GetGridIndex(y, Origin.Y);

    /// <summary>Returns the Z index of a world coordinate in meters.</summary>
    public int GetCellZ(double z)
        => (int)Math.Floor((z - Origin.Z) / CellSize);

    /// <summary>Returns the minimum Z of cells at a Z index, in meters.</summary>
    public double GetCellMinZ(int cellZ)
        => Origin.Z + cellZ * CellSize;

    /// <summary>
    /// Returns the center of a column in world coordinates, in meters.
    /// </summary>
    public Point2d GetColumnCenter(int cellX, int cellY)
        => IndexToWorld(new(cellX + 0.5, cellY + 0.5));

    /// <summary>Converts a point from index space to meters.</summary>
    public Point2d IndexToWorld(Point2d point)
        => Origin.ToPoint2d() + CellSize * point;

    /// <summary>
    /// Counts the columns whose centers lie inside a footprint in index space.
    /// </summary>
    public int CountColumnsInside(ReadOnlySpan<Point2d> footprint)
    {
        var (cellYStart, cellYEnd) = GetCellYRangeInside(footprint);
        var columnCount = 0;
        for (var cellY = cellYStart; cellY < cellYEnd; cellY++)
        {
            var (cellXStart, cellXEnd) = GetCellXRangeInside(footprint, cellY);
            if (cellXEnd > cellXStart)
                columnCount += cellXEnd - cellXStart;
        }
        return columnCount;
    }

    // Returns the row range whose centerlines intersect the index-space footprint.
    public (int Start, int End) GetCellYRangeInside(
        ReadOnlySpan<Point2d> footprint)
    {
        var minY = double.MaxValue;
        var maxY = double.MinValue;
        foreach (var vertex in footprint)
        {
            minY = Math.Min(minY, vertex.Y);
            maxY = Math.Max(maxY, vertex.Y);
        }
        return (
            Math.Max((int)Math.Ceiling(minY - 0.5 - EdgeTolerance), 0),
            Math.Min((int)Math.Floor(maxY - 0.5 + EdgeTolerance) + 1, CellCountY));
    }

    // Returns the column range whose centers lie inside the index-space footprint.
    public (int Start, int End) GetCellXRangeInside(
        ReadOnlySpan<Point2d> footprint,
        int cellY)
    {
        var centerY = cellY + 0.5;
        var minX = double.MaxValue;
        var maxX = double.MinValue;
        for (
            int vertexIndex = 0, previousVertexIndex = footprint.Length - 1;
            vertexIndex < footprint.Length;
            previousVertexIndex = vertexIndex++)
        {
            var edgeStart = footprint[previousVertexIndex];
            var edgeEnd = footprint[vertexIndex];
            if (Math.Min(edgeStart.Y, edgeEnd.Y) > centerY + EdgeTolerance
                || Math.Max(edgeStart.Y, edgeEnd.Y) < centerY - EdgeTolerance)
                continue;

            // Includes both endpoints of horizontal edges on the centerline.
            if (Math.Abs(edgeEnd.Y - edgeStart.Y) <= EdgeTolerance)
            {
                minX = Math.Min(minX, Math.Min(edgeStart.X, edgeEnd.X));
                maxX = Math.Max(maxX, Math.Max(edgeStart.X, edgeEnd.X));
                continue;
            }

            var crossingX = edgeStart.X
                + (centerY - edgeStart.Y)
                    * (edgeEnd.X - edgeStart.X)
                    / (edgeEnd.Y - edgeStart.Y);
            minX = Math.Min(minX, crossingX);
            maxX = Math.Max(maxX, crossingX);
        }
        return (
            Math.Max((int)Math.Ceiling(minX - 0.5 - EdgeTolerance), 0),
            Math.Min((int)Math.Floor(maxX - 0.5 + EdgeTolerance) + 1, CellCountX));
    }

    // Corrects rounding against the grid lines used for polygon clipping.
    private int GetGridIndex(double coordinate, double gridOrigin)
    {
        var gridIndex = (int)((coordinate - gridOrigin) / CellSize);
        return coordinate >= gridOrigin + (gridIndex + 1) * CellSize
            ? gridIndex + 1
            : coordinate < gridOrigin + gridIndex * CellSize
                ? gridIndex - 1
                : gridIndex;
    }
}
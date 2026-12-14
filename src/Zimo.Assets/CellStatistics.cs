namespace Zimo.Assets;

/// <summary>
/// Accumulates statistics over heightfield cells for O(1) excess volume queries.
/// </summary>
/// <remarks>
/// This is a mutable struct.
/// Call Add and Merge on a variable or array element, not on a copy.
/// </remarks>
public struct CellStatistics
{
    public int Count { get; private set; }
    public int MinColumnIndex { get; private set; }
    public int MaxColumnIndex { get; private set; }
    public int MinRowIndex { get; private set; }
    public int MaxRowIndex { get; private set; }
    public double BottomHeightSum { get; private set; }
    public double TopHeightSum { get; private set; }
    public double MinBottomHeight { get; private set; }
    public double MaxTopHeight { get; private set; }

    public static CellStatistics Empty
        => new()
        {
            MinColumnIndex = int.MaxValue,
            MaxColumnIndex = int.MinValue,
            MinRowIndex = int.MaxValue,
            MaxRowIndex = int.MinValue,
            MinBottomHeight = double.MaxValue,
            MaxTopHeight = double.MinValue
        };

    /// <summary>
    /// Gets the excess volume of the cells' bounding box, in cell-meters.
    /// </summary>
    /// <remarks>
    /// The excess is the box volume minus the cells' span heights.
    /// Multiply by the cell area to get cubic meters.
    /// </remarks>
    public readonly double ExcessVolume
    {
        get
        {
            if (Count == 0)
                return 0;

            var verticalSlack = BottomHeightSum - Count * MinBottomHeight
                + Count * MaxTopHeight - TopHeightSum;
            var boundingBoxCellCount = (MaxColumnIndex - MinColumnIndex + 1d)
                * (MaxRowIndex - MinRowIndex + 1d);
            return verticalSlack
                + (boundingBoxCellCount - Count) * (MaxTopHeight - MinBottomHeight);
        }
    }

    public void Add(
        int columnIndex,
        int rowIndex,
        double bottomHeight,
        double topHeight)
    {
        Count++;
        MinColumnIndex = Math.Min(MinColumnIndex, columnIndex);
        MaxColumnIndex = Math.Max(MaxColumnIndex, columnIndex);
        MinRowIndex = Math.Min(MinRowIndex, rowIndex);
        MaxRowIndex = Math.Max(MaxRowIndex, rowIndex);
        BottomHeightSum += bottomHeight;
        TopHeightSum += topHeight;
        MinBottomHeight = double.MinNative(MinBottomHeight, bottomHeight);
        MaxTopHeight = double.MaxNative(MaxTopHeight, topHeight);
    }

    public void Merge(in CellStatistics other)
    {
        Count += other.Count;
        MinColumnIndex = Math.Min(MinColumnIndex, other.MinColumnIndex);
        MaxColumnIndex = Math.Max(MaxColumnIndex, other.MaxColumnIndex);
        MinRowIndex = Math.Min(MinRowIndex, other.MinRowIndex);
        MaxRowIndex = Math.Max(MaxRowIndex, other.MaxRowIndex);
        BottomHeightSum += other.BottomHeightSum;
        TopHeightSum += other.TopHeightSum;
        MinBottomHeight = double.MinNative(MinBottomHeight, other.MinBottomHeight);
        MaxTopHeight = double.MaxNative(MaxTopHeight, other.MaxTopHeight);
    }
}
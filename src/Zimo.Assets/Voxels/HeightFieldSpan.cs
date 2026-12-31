namespace Zimo.Assets.Voxels;

/// <summary>
/// Represents a vertical run of cells with an inclusive start and exclusive end
/// along Z.
/// </summary>
/// <remarks>Based on Recast's heightfield spans.</remarks>
internal readonly record struct HeightFieldSpan(
    int CellZStart,
    int CellZEnd)
{
    /// <summary>Tests whether the span covers <paramref name="other"/>.</summary>
    public bool Contains(HeightFieldSpan other)
        => CellZStart <= other.CellZStart && CellZEnd >= other.CellZEnd;

    /// <summary>Returns the smallest span covering both spans.</summary>
    public HeightFieldSpan Union(HeightFieldSpan other)
        => new(
            Math.Min(CellZStart, other.CellZStart),
            Math.Max(CellZEnd, other.CellZEnd));

    /// <summary>
    /// Expands the span in both directions, clamped to 0 and
    /// <paramref name="maxCellZEnd"/>.
    /// </summary>
    public HeightFieldSpan Inflate(int cellCount, int maxCellZEnd)
        => new(
            Math.Max(CellZStart - cellCount, 0),
            Math.Min(CellZEnd + cellCount, maxCellZEnd));
}
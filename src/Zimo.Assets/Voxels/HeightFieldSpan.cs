namespace Zimo.Assets.Voxels;

/// <summary>
/// Represents a vertical run of voxels with an inclusive start layer and 
/// exclusive end layer.
/// </summary>
/// <remarks>Based on Recast's heightfield spans.</remarks>
internal readonly record struct HeightFieldSpan(
    int LayerStart,
    int LayerEnd)
{
    /// <summary>Tests whether the span covers <paramref name="other"/>.</summary>
    public bool Contains(HeightFieldSpan other)
        => LayerStart <= other.LayerStart && LayerEnd >= other.LayerEnd;

    public bool IsEmpty
        => LayerStart >= LayerEnd;

    public HeightFieldSpan Intersect(int layerStart, int layerEnd)
        => new(
            Math.Max(LayerStart, layerStart),
            Math.Min(LayerEnd, layerEnd));

    /// <summary>Returns the smallest span covering both spans.</summary>
    public HeightFieldSpan Union(HeightFieldSpan other)
        => new(
            Math.Min(LayerStart, other.LayerStart),
            Math.Max(LayerEnd, other.LayerEnd));

    /// <summary>
    /// Expands the span in both directions, clamped to layer 0 and
    /// <paramref name="maxLayerEnd"/>.
    /// </summary>
    public HeightFieldSpan Inflate(int layerCount, int maxLayerEnd)
        => new(
            Math.Max(LayerStart - layerCount, 0),
            Math.Min(LayerEnd + layerCount, maxLayerEnd));
}
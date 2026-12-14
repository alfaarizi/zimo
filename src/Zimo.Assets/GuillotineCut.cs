using Zimo.Core.Numerics;

namespace Zimo.Assets;

/// <summary>Represents a guillotine cut along a heightfield grid line.</summary>
/// <param name="Axis">
/// The axis the cut crosses. A cut across <see cref="Axis2d.X"/> is a line of
/// constant x.
/// </param>
/// <param name="LineIndex">
/// The grid line index along <paramref name="Axis"/>. Cells with a lower column or
/// row index form the lower region, and the others form the upper region.
/// </param>
/// <param name="Start">The start of the cut, in meters.</param>
/// <param name="End">The end of the cut, in meters.</param>
/// <param name="RemovedVolume">
/// The excess volume the cut removed, in cubic meters.
/// </param>
public readonly record struct GuillotineCut(
    Axis2d Axis,
    int LineIndex,
    Point2d Start,
    Point2d End,
    double RemovedVolume);
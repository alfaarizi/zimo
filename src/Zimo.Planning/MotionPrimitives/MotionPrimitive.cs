using System.Collections.Immutable;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.MotionPrimitives;

/// <summary>Represents a drive between two grid poses.</summary>
/// <param name="StartHeadingIndex">
/// The starting heading index in <see cref="HeadingCells"/>.
/// </param>
/// <param name="EndCell">
/// The ending cell offset of the aircraft's main gear center.
/// </param>
/// <param name="EndHeadingIndex">
/// The ending heading index in <see cref="HeadingCells"/>.
/// </param>
/// <param name="Length">The distance traveled by the tug, in meters.</param>
/// <param name="States">
/// The vehicle states along the drive, starting with the aircraft at the origin.
/// The tug, towbar and aircraft are aligned in the first and last states.
/// </param>
/// <remarks>
/// Traversing the states in reverse represents driving the aircraft backward.
/// Based on Nav2's and SBPL's motion primitives.
/// </remarks>
internal sealed record MotionPrimitive(
    int StartHeadingIndex,
    Point2i EndCell,
    int EndHeadingIndex,
    double Length,
    ImmutableArray<ArticulatedVehicleState> States)
{
    // Heading indices at their cells, seen from above:
    //
    //    Y
    //       +----+----+----+----+----+
    //    2  |    |  5 |    |  3 |    |
    //       +----+----+----+----+----+
    //    1  |  7 |  6 |  4 |  2 |  1 |
    //       +----+----+----+----+----+
    //    0  |    |  8 | ## |  0 |    |  ## start cell
    //       +----+----+----+----+----+
    //   -1  |  9 | 10 | 12 | 14 | 15 |
    //       +----+----+----+----+----+
    //   -2  |    | 11 |    | 13 |    |
    //       +----+----+----+----+----+  X
    //         -2   -1    0    1    2

    /// <summary>
    /// Gets the nearest grid-cell offset for each heading, counterclockwise from +X.
    /// </summary>
    /// <remarks>
    /// Each heading points at a cell, keeping straight drives on the grid.
    /// </remarks>
    public static ImmutableArray<Point2i> HeadingCells { get; } =
    [
        new(1, 0), new(2, 1), new(1, 1), new(1, 2),
        new(0, 1), new(-1, 2), new(-1, 1), new(-2, 1),
        new(-1, 0), new(-2, -1), new(-1, -1), new(-1, -2),
        new(0, -1), new(1, -2), new(1, -1), new(2, -1)
    ];
}
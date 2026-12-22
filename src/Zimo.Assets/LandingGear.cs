using System.Runtime.InteropServices;
using Zimo.Core.Numerics;

namespace Zimo.Assets;

/// <summary>Represents aircraft landing gear contact geometry.</summary>
/// <remarks>
/// Coordinates are in the model frame, Z up. The towed gear is the nose gear or
/// tailwheel lifted by a tug. Heading runs from the main gear to the towed gear.
/// </remarks>
/// <param name="MainGearCenter">The midpoint between the main gear.</param>
/// <param name="Track">
/// The distance across the heading between the outermost main gear, in meters.
/// </param>
/// <param name="TowedGearCenter">The center of the towed gear.</param>
/// <param name="FloorZ">
/// The Z of the floor under the main gear center, in meters.
/// </param>
public readonly record struct LandingGear(
    Point2d MainGearCenter,
    double Track,
    Point2d TowedGearCenter,
    double FloorZ)
{
    // Maximum vertex height above the floor for contact detection, in meters.
    private const double MaxContactHeight = 0.05;

    // Minimum leg spacing, in meters. Groups nearby wheels and constrains
    // floor fitting.
    private const double MinLegSpacing = 1;

    // Edge length of the cells that join contacts into patches, in meters. Two
    // contacts in touching cells lie within 2 sqrt 2 cells of each other, so
    // within the leg spacing, and no patch spans two legs.
    private const double ContactCellSize = MinLegSpacing / 3;

    // Maximum floor slope, approximately tan(1 degree).
    // Hangar floors slope toward drains (USACE ETL 1110-3-485).
    private const double MaxFloorSlope = 0.0175;

    // Maximum mirrored main gear position error, in meters. Allows observed model
    // asymmetry (0.13 m) and false-heading error (0.22 m).
    private const double SymmetryTolerance = 0.25;

    /// <summary>
    /// Gets the distance between the main and towed gear centers, in meters.
    /// </summary>
    public double Wheelbase
        => Point2d.Distance(MainGearCenter, TowedGearCenter);

    /// <summary>
    /// Gets the landing gear pose in the model frame, centered at the main
    /// gear and heading toward the towed gear.
    /// </summary>
    public Pose2d Pose
    {
        get
        {
            var heading = TowedGearCenter - MainGearCenter;
            return new(
                MainGearCenter.X,
                MainGearCenter.Y,
                Math.Atan2(heading.Y, heading.X));
        }
    }

    /// <summary>
    /// Detects landing gear contacts from an aircraft mesh at any heading.
    /// </summary>
    /// <param name="vertices">The mesh's vertices in the model frame.</param>
    /// <param name="landingGear">The landing gear, if detected.</param>
    /// <returns>
    /// <see langword="true"/> if the floor slope is within 1 degree and a
    /// unique best towed gear candidate provides sufficient main gear symmetry;
    /// otherwise, <see langword="false"/>.
    /// </returns>
    /// <remarks>
    /// Fits a supporting floor plane by tilting from the lowest vertex, then rotating
    /// about the first contact edge. Groups near-floor vertices into 8-connected
    /// patches, then nearby patches into legs with equal patch weights. Selects the
    /// towed gear by main gear symmetry. Based on gift wrapping for convex hull facets.
    /// </remarks>
    public static bool TryDetect(
        ReadOnlySpan<Point3d> vertices,
        out LandingGear landingGear)
    {
        landingGear = default;
        if (vertices.IsEmpty)
            return false;

        // Finds the lowest vertex.
        var lowestVertexIndex = 0;
        for (var vertexIndex = 0; vertexIndex < vertices.Length; vertexIndex++)
            if (vertices[vertexIndex].Z < vertices[lowestVertexIndex].Z)
                lowestVertexIndex = vertexIndex;

        // Tilts the plane to the vertex of least slope, comparing squared slopes.
        var (pivotX, pivotY, pivotZ) = vertices[lowestVertexIndex];
        var pivot = new Point2d(pivotX, pivotY);
        var (edgeEndIndex, edgeRise, edgeSquaredLength) = (-1, 0.0, 0.0);
        for (var vertexIndex = 0; vertexIndex < vertices.Length; vertexIndex++)
        {
            var (x, y, z) = vertices[vertexIndex];
            var offset = new Point2d(x, y) - pivot;
            var squaredLength = Point2d.Dot(offset, offset);
            var rise = z - pivotZ;
            if (squaredLength >= MinLegSpacing * MinLegSpacing
                && (edgeEndIndex < 0
                    || rise * rise * edgeSquaredLength
                        < edgeRise * edgeRise * squaredLength))
                (edgeEndIndex, edgeRise, edgeSquaredLength)
                    = (vertexIndex, rise, squaredLength);
        }
        if (edgeEndIndex < 0)
            return false;

        // Rotates the plane about the contact edge by the smallest supporting slope.
        var edgeLength = Math.Sqrt(edgeSquaredLength);
        var edgeSlope = edgeRise / edgeLength;
        var edgeDirection
            = (vertices[edgeEndIndex].ToPoint2d() - pivot) / edgeLength;
        var leftSlope = double.PositiveInfinity;
        var rightSlope = double.NegativeInfinity;
        for (var vertexIndex = 0; vertexIndex < vertices.Length; vertexIndex++)
        {
            var (x, y, z) = vertices[vertexIndex];
            var offset = new Point2d(x, y) - pivot;
            var across = Point2d.Cross(edgeDirection, offset);
            if (Math.Abs(across) < MinLegSpacing)
                continue;

            var along = Point2d.Dot(edgeDirection, offset);
            var slope = (z - pivotZ - edgeSlope * along) / across;
            if (across > 0)
                leftSlope = Math.Min(leftSlope, slope);
            else
                rightSlope = Math.Max(rightSlope, slope);
        }
        var crossSlope = leftSlope <= -rightSlope ? leftSlope : rightSlope;
        var (slopeX, slopeY) = edgeSlope * edgeDirection
            - crossSlope * new Point2d(edgeDirection.Y, -edgeDirection.X);
        // Rejects excessive and NaN floor slopes.
        if (!(slopeX * slopeX + slopeY * slopeY <= MaxFloorSlope * MaxFloorSlope))
            return false;

        // Accumulates near-floor contact vertices per grid cell.
        Dictionary<Point2i, (Point2d Sum, int Count)> contactsByCell = [];
        foreach (var (x, y, z) in vertices)
        {
            if (z > GetFloorZ(x, y) + MaxContactHeight)
                continue;

            Point2i cell = new(
                (int)Math.Floor(x / ContactCellSize),
                (int)Math.Floor(y / ContactCellSize));
            var (sum, count) = contactsByCell.GetValueOrDefault(cell);
            contactsByCell[cell] = (sum + new Point2d(x, y), count + 1);
        }

        // Groups 8-connected cells into patches and computes their contact centroids.
        List<Point2d> patchCenters = [];
        HashSet<Point2i> joinedCells = [];
        Queue<Point2i> pendingCells = new();
        foreach (var firstCell in contactsByCell.Keys)
        {
            if (!joinedCells.Add(firstCell))
                continue;

            pendingCells.Enqueue(firstCell);
            var (sum, count) = (new Point2d(0, 0), 0);
            while (pendingCells.TryDequeue(out var cell))
            {
                var (cellSum, cellCount) = contactsByCell[cell];
                (sum, count) = (sum + cellSum, count + cellCount);
                for (var cellY = cell.Y - 1; cellY <= cell.Y + 1; cellY++)
                    for (var cellX = cell.X - 1; cellX <= cell.X + 1; cellX++)
                        if (contactsByCell.ContainsKey(new(cellX, cellY))
                            && joinedCells.Add(new(cellX, cellY)))
                            pendingCells.Enqueue(new(cellX, cellY));
            }
            patchCenters.Add(sum / count);
        }

        if (!TryFindTowedLeg(
            GroupIntoLegs(patchCenters),
            out var mainGearCenter,
            out var track,
            out var towedGearCenter))
            return false;

        landingGear = new(
            mainGearCenter,
            track,
            towedGearCenter,
            GetFloorZ(mainGearCenter.X, mainGearCenter.Y));
        return true;

        double GetFloorZ(double x, double y)
            => pivotZ + slopeX * (x - pivotX) + slopeY * (y - pivotY);

        // Groups nearby patches into legs, using equal patch weights for the centroids.
        static List<Point2d> GroupIntoLegs(List<Point2d> patchCenters)
        {
            List<Point2d> legCenters = [];
            HashSet<int> groupedPatchIndices = [];
            Stack<int> pendingPatchIndices = new();
            List<Point2d> legPatchCenters = [];
            for (
                var firstPatchIndex = 0;
                firstPatchIndex < patchCenters.Count;
                firstPatchIndex++)
            {
                if (!groupedPatchIndices.Add(firstPatchIndex))
                    continue;

                pendingPatchIndices.Push(firstPatchIndex);
                legPatchCenters.Clear();
                while (pendingPatchIndices.TryPop(out var patchIndex))
                {
                    legPatchCenters.Add(patchCenters[patchIndex]);
                    for (
                        var otherPatchIndex = 0;
                        otherPatchIndex < patchCenters.Count;
                        otherPatchIndex++)
                        if (Point2d.Distance(
                                patchCenters[patchIndex],
                                patchCenters[otherPatchIndex]) < MinLegSpacing
                            && groupedPatchIndices.Add(otherPatchIndex))
                            pendingPatchIndices.Push(otherPatchIndex);
                }
                legCenters.Add(Point2d.ComputeCentroid(
                    CollectionsMarshal.AsSpan(legPatchCenters)));
            }
            return legCenters;
        }

        // Selects the towed leg with the best main gear symmetry,
        // rejecting ambiguous candidates.
        static bool TryFindTowedLeg(
            List<Point2d> legCenters,
            out Point2d mainGearCenter,
            out double track,
            out Point2d towedGearCenter)
        {
            (mainGearCenter, track, towedGearCenter) = (default, 0, default);
            var leastAsymmetry = double.PositiveInfinity;
            var runnerUpAsymmetry = double.PositiveInfinity;
            foreach (var towedLegCenter in legCenters)
            {
                Point2d[] mainLegCenters
                    = [.. legCenters.Where(center => center != towedLegCenter)];
                if (mainLegCenters.Length < 2)
                    continue;

                var mainCenter = Point2d.ComputeCentroid(mainLegCenters);
                var wheelbase = Point2d.Distance(mainCenter, towedLegCenter);
                var heading = (towedLegCenter - mainCenter) / wheelbase;
                var minAcross = double.PositiveInfinity;
                var maxAcross = double.NegativeInfinity;
                var asymmetry = 0.0;
                foreach (var mainLegCenter in mainLegCenters)
                {
                    var offset = mainLegCenter - mainCenter;
                    var along = Point2d.Dot(heading, offset);
                    var across = Point2d.Cross(heading, offset);
                    minAcross = Math.Min(minAcross, across);
                    maxAcross = Math.Max(maxAcross, across);
                    var mirroredLegCenter = mainCenter + along * heading
                        + across * new Point2d(heading.Y, -heading.X);
                    asymmetry = Math.Max(
                        asymmetry,
                        along < wheelbase - MinLegSpacing
                            ? mainLegCenters
                                .Where(twinCenter => twinCenter != mainLegCenter)
                                .Min(twinCenter => Point2d.Distance(
                                    mirroredLegCenter,
                                    twinCenter))
                            : double.PositiveInfinity);
                }
                if (maxAcross - minAcross < MinLegSpacing)
                    continue;

                if (asymmetry < leastAsymmetry)
                {
                    (runnerUpAsymmetry, leastAsymmetry)
                        = (leastAsymmetry, asymmetry);
                    (mainGearCenter, track, towedGearCenter)
                        = (mainCenter, maxAcross - minAcross, towedLegCenter);
                }
                else
                    runnerUpAsymmetry = Math.Min(runnerUpAsymmetry, asymmetry);
            }
            return leastAsymmetry <= SymmetryTolerance
                && runnerUpAsymmetry >= leastAsymmetry + SymmetryTolerance / 2;
        }
    }
}
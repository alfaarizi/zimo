using System.Collections.Immutable;
using Zimo.Core.Numerics;
using Zimo.Planning.MotionPrimitives;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests.MotionPrimitives;

public sealed class MotionPrimitiveGeneratorTests
{
    private const double CellSize = 0.5;
    private const double LimitFactor = 0.8;

    /// <summary>
    /// Gets each tug and aircraft, and the shortest known drive that turns it by 90
    /// degrees within the scaled limits when it may end between cells, in meters.
    /// </summary>
    /// <remarks>
    /// The shortest there is for the Mototok, in closed form, and the LEKTRO, by
    /// integrating full steering into and out of a steady turn. The shortest that a
    /// search found for the Eagle.
    /// </remarks>
    public static TheoryData<string, string, double> Pairs
        => new()
        {
            { "mototok_twin_7500_ng", "cessna_172", 6.38 },
            { "mototok_twin_7500_ng", "piper_pa_23_250", 17.27 },
            { "mototok_twin_7500_ng", "pilatus_pc_24", 14.87 },
            { "mototok_twin_7500_ng", "dassault_falcon_7x", 15.74 },
            { "lektro_ap8800sda_ez", "cessna_172", 9.23 },
            { "lektro_ap8800sda_ez", "piper_pa_23_250", 22.00 },
            { "lektro_ap8800sda_ez", "pilatus_pc_24", 17.54 },
            { "lektro_ap8800sda_ez", "dassault_falcon_7x", 18.65 },
            { "eagle_ett_12", "cessna_172", 16.45 },
            { "eagle_ett_12", "piper_pa_23_250", 22.75 },
            { "eagle_ett_12", "pilatus_pc_24", 25.44 },
            { "eagle_ett_12", "dassault_falcon_7x", 29.41 }
        };

    [Theory]
    [MemberData(nameof(Pairs))]
    public void Generate_EveryPair_GoesStraightAndTurnsToFourHeadingsEachWay(
        string tugName,
        string aircraftName,
        double shortestLength)
    {
        var primitives = MotionPrimitiveGenerator.Generate(
            CreateVehicle(tugName, aircraftName), CellSize);

        for (var headingIndex = 0; headingIndex < 16; headingIndex++)
            Assert.Equal(
                Enumerable.Range(headingIndex + 12, 9)
                    .Select(index => index % 16)
                    .Order(),
                primitives
                    .Where(primitive => primitive.StartHeadingIndex == headingIndex)
                    .Select(primitive => primitive.EndHeadingIndex)
                    .Order());
        // A straight goes no further than the nearest cell.
        Assert.All(
            primitives.Where(primitive
                => primitive.StartHeadingIndex == primitive.EndHeadingIndex),
            primitive => Assert.Equal(
                MotionPrimitive.HeadingCells[primitive.StartHeadingIndex],
                primitive.EndCell));
        // The grid and the smooth steering cost at most a quarter.
        Assert.All(
            primitives.Where(primitive => Math.Abs(
                primitive.EndHeadingIndex - primitive.StartHeadingIndex) is 4 or 12),
            primitive => Assert.InRange(
                primitive.Length, shortestLength, 1.25 * shortestLength));
    }

    [Theory]
    [InlineData("mototok_twin_7500_ng", "cessna_172", 601.59)]
    [InlineData("mototok_twin_7500_ng", "piper_pa_23_250", 1469.40)]
    [InlineData("mototok_twin_7500_ng", "pilatus_pc_24", 1264.81)]
    [InlineData("mototok_twin_7500_ng", "dassault_falcon_7x", 1328.12)]
    [InlineData("lektro_ap8800sda_ez", "cessna_172", 942.90)]
    [InlineData("lektro_ap8800sda_ez", "piper_pa_23_250", 1883.76)]
    [InlineData("lektro_ap8800sda_ez", "pilatus_pc_24", 1707.12)]
    [InlineData("lektro_ap8800sda_ez", "dassault_falcon_7x", 1902.76)]
    [InlineData("eagle_ett_12", "cessna_172", 1741.97)]
    [InlineData("eagle_ett_12", "piper_pa_23_250", 2450.13)]
    [InlineData("eagle_ett_12", "pilatus_pc_24", 2653.46)]
    [InlineData("eagle_ett_12", "dassault_falcon_7x", 3018.54)]
    public void Generate_EveryPair_DrivesNoFurtherInAllThanBefore(
        string tugName,
        string aircraftName,
        double totalLength)
        => Assert.InRange(
            MotionPrimitiveGenerator
                .Generate(CreateVehicle(tugName, aircraftName), CellSize)
                .Sum(primitive => primitive.Length),
            0,
            totalLength + 0.01);

    [Theory]
    [MemberData(nameof(Pairs))]
    public void Generate_EveryPair_JoinsGridPosesInLine(
        string tugName,
        string aircraftName,
        double _)
    {
        var vehicle = CreateVehicle(tugName, aircraftName);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertJoinsGridPoses(vehicle, primitives);
    }

    [Theory]
    [MemberData(nameof(Pairs))]
    public void Generate_EveryPair_DrivesWithinItsLimits(
        string tugName,
        string aircraftName,
        double _)
    {
        var vehicle = CreateVehicle(tugName, aircraftName);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertDrivable(vehicle, primitives);
    }

    [Theory]
    [InlineData("cessna_172", 0.75)]
    [InlineData("piper_pa_23_250", 0.7)]
    public void Generate_EagleAtAnotherShareOfItsLimits_DrivesWithinThem(
        string aircraftName,
        double factor)
    {
        var vehicle = new ArticulatedVehicle(
            Playground.LoadTug("eagle_ett_12").Info,
            Playground.LoadAircraft(aircraftName).Info)
            .ScaleLimits(factor);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertDrivable(vehicle, primitives);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("eagle_ett_12")]
    public void Generate_AckermannTug_SteersFromStraightAndBack(string tugName)
    {
        var vehicle = CreateVehicle(tugName, "dassault_falcon_7x");

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        Assert.All(
            primitives.Where(primitive
                => primitive.StartHeadingIndex != primitive.EndHeadingIndex),
            primitive =>
            {
                var curvatures = primitive.States
                    .Zip(primitive.States.Skip(1), MeasureStep)
                    .Select(step => step.Turn / step.Length)
                    .Where(curvature => Math.Abs(curvature) > 1e-9)
                    .ToList();
                // Extends the first two and the last two steps to the turn's ends.
                Assert.Equal(0, 1.5 * curvatures[0] - 0.5 * curvatures[1], 0.05);
                Assert.Equal(0, 1.5 * curvatures[^1] - 0.5 * curvatures[^2], 0.05);
            });
    }

    [Theory]
    [InlineData("cessna_172")]
    [InlineData("piper_pa_23_250")]
    [InlineData("pilatus_pc_24")]
    [InlineData("dassault_falcon_7x")]
    public void Generate_Mototok_TurnsNearlyAsShortAsOverAllCells(
        string aircraftName)
    {
        var vehicle = CreateVehicle("mototok_twin_7500_ng", aircraftName);
        var wheelbase = vehicle.AircraftInfo.Wheelbase;
        var minRadius = wheelbase / Math.Tan(vehicle.AircraftInfo.MaxTowingAngle);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        Assert.All(
            primitives.Where(primitive
                => primitive.StartHeadingIndex != primitive.EndHeadingIndex),
            primitive => Assert.InRange(
                primitive.Length / ComputeMinLength(primitive), 1 - 1e-9, 1.05));

        // The shortest drive whose main gear path is a line, an arc and a line. The
        // tug pivots, so its length follows from the widest arc to each cell.
        double ComputeMinLength(MotionPrimitive primitive)
        {
            var startHeading = GetHeading(primitive.States[0]);
            var endHeading = GetHeading(primitive.States[^1]);
            var start = new Point2d(Math.Cos(startHeading), Math.Sin(startHeading));
            var end = new Point2d(Math.Cos(endHeading), Math.Sin(endHeading));
            var cross = Point2d.Cross(start, end);
            var turnAngle = Math.Abs(endHeading - startHeading);
            return (
                from cellX in Enumerable.Range(-40, 81)
                from cellY in Enumerable.Range(-40, 81)
                let cell = CellSize * new Point2d(cellX, cellY)
                let startLength = Point2d.Cross(cell, end) / cross
                let endLength = Point2d.Cross(start, cell) / cross
                let tangentLength = Math.Min(startLength, endLength)
                let radius = tangentLength / Math.Tan(turnAngle / 2)
                where radius >= minRadius
                select startLength + endLength - 2 * tangentLength
                    + turnAngle * double.Hypot(radius, wheelbase)).Min();
        }

        double GetHeading(ArticulatedVehicleState state)
            => vehicle.GetAircraftPose(state).Theta;
    }

    [Fact]
    public void Generate_StiffTugWithTowbar_KeepsSteeringToSwingItWith()
    {
        // Full steering can't hold this towbar at its limit.
        var vehicle = new ArticulatedVehicle(
            new(
                MotionModel.Ackermann,
                hitchOffset: 2,
                wheelbase: 4,
                maxSteerAngle: 0.4,
                towbarLength: 3,
                maxTowbarAngle: 1),
            Playground.LoadAircraft("pilatus_pc_24").Info)
            .ScaleLimits(LimitFactor);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertDrivable(vehicle, primitives);
        Assert.InRange(primitives.Max(primitive => primitive.Length), 0, 42);
    }

    [Fact]
    public void Generate_TugWithLittleSteering_TurnsWithinIt()
    {
        // Its steering can hold only a small part of the towing angle limit.
        var vehicle = new ArticulatedVehicle(
            new(
                MotionModel.Ackermann,
                hitchOffset: 0,
                wheelbase: 3.5,
                maxSteerAngle: 0.095),
            new(wheelbase: 2.65, maxTowingAngle: 1.37))
            .ScaleLimits(LimitFactor);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertDrivable(vehicle, primitives);
    }

    [Theory]
    [InlineData("cessna_172")]
    [InlineData("piper_pa_23_250")]
    [InlineData("pilatus_pc_24")]
    public void Generate_DifferentialDriveTugWithTowbar_TurnsUpToTheLimit(
        string aircraftName)
    {
        // The tightest arc holds the towing angle limit, just past it by rounding.
        var vehicle = new ArticulatedVehicle(
            new(
                MotionModel.DifferentialDrive,
                hitchOffset: 0,
                towbarLength: 4,
                maxTowbarAngle: 1.5),
            Playground.LoadAircraft(aircraftName).Info)
            .ScaleLimits(LimitFactor);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertDrivable(vehicle, primitives);
        Assert.Equal(
            vehicle.AircraftInfo.MaxTowingAngle,
            primitives.Max(primitive
                => primitive.States.Max(state => state.TowingAngle)),
            1e-6);
    }

    [Theory]
    [InlineData(0.84, 3.11, 1.422, 4.31, 0.244, 54)]
    [InlineData(2, 4.5, 1, 11, 0.2, 170)]
    public void Generate_TowbarThatSwingsPastASmallTowingAngle_SwingsItLess(
        double hitchOffset,
        double towbarLength,
        double maxTowbarAngle,
        double wheelbase,
        double maxTowingAngle,
        double maxLength)
    {
        // Turning this tug in place to the towbar angle limit takes the aircraft
        // past its own.
        var vehicle = new ArticulatedVehicle(
            new(
                MotionModel.DifferentialDrive,
                hitchOffset,
                towbarLength: towbarLength,
                maxTowbarAngle: maxTowbarAngle),
            new(wheelbase, maxTowingAngle))
            .ScaleLimits(LimitFactor);

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertDrivable(vehicle, primitives);
        Assert.InRange(
            primitives.Max(primitive => primitive.Length), 0, maxLength);
    }

    [Fact]
    public void Generate_TowingAngleLimitPast90Degrees_TurnsWithinItsSteering()
    {
        // Its steering can hold angles near the limit, but none halfway there.
        var vehicle = new ArticulatedVehicle(
            new(
                MotionModel.Ackermann,
                hitchOffset: -0.405,
                wheelbase: 4.535,
                maxSteerAngle: 0.065),
            new(wheelbase: 5.004, maxTowingAngle: 3.074));

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertJoinsGridPoses(vehicle, primitives);
        AssertDrivable(vehicle, primitives);
    }

    [Fact]
    public void Generate_TurnThatEndsOnACell_AddsNoLine()
    {
        // At 90 degrees the aircraft turns about its main gear, on the same cell.
        var vehicle = new ArticulatedVehicle(
            Playground.LoadTug("mototok_twin_7500_ng").Info,
            new(wheelbase: 5, maxTowingAngle: Math.PI / 2));

        var primitives = MotionPrimitiveGenerator.Generate(vehicle, CellSize);

        AssertJoinsGridPoses(vehicle, primitives);
        AssertDrivable(vehicle, primitives);
        Assert.All(
            primitives.Where(primitive
                => primitive.StartHeadingIndex != primitive.EndHeadingIndex),
            primitive => Assert.Equal(new(0, 0), primitive.EndCell));
    }

    [Theory]
    [InlineData(1.5, 3, 0.02, 4.5)]
    // Its one turn is wider than the turn between two headings.
    [InlineData(1.5, 3, 0.1, 4.5)]
    // The hitch is too far ahead of the axle.
    [InlineData(-1.916, 2.5, 0.6, null)]
    [InlineData(-2, 2.5, 0.6, 1.5)]
    [InlineData(-1.9, 4, 0.9, 5.5)]
    public void Generate_NoTurnWithinTheLimits_Throws(
        double hitchOffset,
        double wheelbase,
        double maxSteerAngle,
        double? towbarLength)
    {
        var vehicle = new ArticulatedVehicle(
            new(
                MotionModel.Ackermann,
                hitchOffset,
                wheelbase,
                maxSteerAngle,
                towbarLength,
                towbarLength is null ? null : 1.2),
            new(wheelbase: 1.651, maxTowingAngle: Math.PI / 2));

        Assert.Throws<ArgumentException>(
            () => MotionPrimitiveGenerator.Generate(vehicle, CellSize));
    }

    [Theory]
    [InlineData(0)]
    [InlineData(-0.5)]
    public void Generate_CellSizeNotPositive_Throws(double cellSize)
    {
        var vehicle = CreateVehicle("mototok_twin_7500_ng", "cessna_172");

        Assert.Throws<ArgumentOutOfRangeException>(
            () => MotionPrimitiveGenerator.Generate(vehicle, cellSize));
    }

    private static ArticulatedVehicle CreateVehicle(
        string tugName,
        string aircraftName)
        => new ArticulatedVehicle(
            Playground.LoadTug(tugName).Info,
            Playground.LoadAircraft(aircraftName).Info)
            .ScaleLimits(LimitFactor);

    private static void AssertJoinsGridPoses(
        ArticulatedVehicle vehicle,
        ImmutableArray<MotionPrimitive> primitives)
    {
        Assert.All(primitives, primitive =>
        {
            AssertInLine(
                primitive.States[0], new(0, 0), primitive.StartHeadingIndex);
            AssertInLine(
                primitive.States[^1], primitive.EndCell, primitive.EndHeadingIndex);
        });

        void AssertInLine(
            ArticulatedVehicleState state,
            Point2i cell,
            int headingIndex)
        {
            var aircraftPose = vehicle.GetAircraftPose(state);
            var (x, y) = MotionPrimitive.HeadingCells[headingIndex];
            Assert.Equal(CellSize * cell.X, aircraftPose.X, 1e-6);
            Assert.Equal(CellSize * cell.Y, aircraftPose.Y, 1e-6);
            Assert.Equal(
                0,
                Pose2d.NormalizeAngle(aircraftPose.Theta - Math.Atan2(y, x)),
                1e-6);
            Assert.Equal(0, state.TowingAngle, 1e-6);
            Assert.Equal(0, state.TowbarAngle, 1e-6);
        }
    }

    // Drives each step again at its mean curvature, as only the states are stored.
    private static void AssertDrivable(
        ArticulatedVehicle vehicle,
        ImmutableArray<MotionPrimitive> primitives)
    {
        var (tugInfo, aircraftInfo) = (vehicle.TugInfo, vehicle.AircraftInfo);
        foreach (var primitive in primitives)
        {
            var travel = 0.0;
            foreach (var (before, after) in primitive.States.Zip(
                primitive.States.Skip(1)))
            {
                var (length, turn) = MeasureStep(before, after);
                var redrivenState = length > 0
                    ? vehicle.Propagate(
                        before,
                        length,
                        1,
                        turn / length,
                        turn / length,
                        turn / length)
                    : vehicle.Propagate(before, turn, 0, 1, 1, 1);
                var redrivenPose = vehicle.GetAircraftPose(redrivenState);
                var aircraftPose = vehicle.GetAircraftPose(after);
                travel += length;

                Assert.InRange(length + Math.Abs(turn), 1e-6, double.MaxValue);
                Assert.InRange(length, 0, 0.25 + 1e-6);
                Assert.InRange(
                    Math.Abs(after.TowingAngle - before.TowingAngle), 0, 0.1);
                Assert.InRange(
                    Math.Abs(after.TowbarAngle - before.TowbarAngle), 0, 0.1);
                if (tugInfo.MotionModel == MotionModel.Ackermann)
                    // To a thousandth, as the steering is sampled along each
                    // transition curve.
                    Assert.InRange(
                        Math.Abs(turn),
                        0,
                        1.001 * tugInfo.MaxCurvature * length + 1e-6);
                Assert.InRange(
                    Math.Abs(after.TowingAngle),
                    0,
                    aircraftInfo.MaxTowingAngle + 1e-9);
                Assert.InRange(
                    Math.Abs(after.TowbarAngle),
                    0,
                    (tugInfo.MaxTowbarAngle ?? 0) + 1e-9);
                Assert.Equal(redrivenPose.X, aircraftPose.X, 2e-3);
                Assert.Equal(redrivenPose.Y, aircraftPose.Y, 2e-3);
                Assert.Equal(redrivenPose.Theta, aircraftPose.Theta, 2e-3);
            }
            Assert.Equal(travel, primitive.Length, 1e-3);
        }
    }

    // Measures the arc between two states.
    private static (double Length, double Turn) MeasureStep(
        ArticulatedVehicleState before,
        ArticulatedVehicleState after)
    {
        var chord = Point2d.Distance(
            new(before.TugPose.X, before.TugPose.Y),
            new(after.TugPose.X, after.TugPose.Y));
        var halfTurn = (after.TugPose.Theta - before.TugPose.Theta) / 2;
        return (
            halfTurn == 0 ? chord : chord * halfTurn / Math.Sin(halfTurn),
            2 * halfTurn);
    }
}
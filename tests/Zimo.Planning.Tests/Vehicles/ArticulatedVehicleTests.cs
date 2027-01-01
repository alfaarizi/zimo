using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests.Vehicles;

public class ArticulatedVehicleTests
{
    private const double Degree = Math.PI / 180;

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("mototok_twin_7500_ng")]
    [InlineData("eagle_ett_12")]
    public void Couple_TugNearTheTowedGear_KeepsItsHeadingAndTheAircraft(
        string tugName)
    {
        var vehicle = Playground.CreateArticulatedVehicle(tugName);
        var aircraftPose = new Pose2d(3, -4, 2.5);
        var towedGear = aircraftPose.TransformPoint(
            new(vehicle.AircraftInfo.Wheelbase, 0));
        // The hitch 0.3 m off the gear, or off the towbar's reach, and the tug
        // turned past pi from the aircraft.
        var heading = aircraftPose.Theta + 3.5;
        var hitch = towedGear + ((vehicle.TugInfo.TowbarLength ?? 0) + 0.3)
            * new Point2d(Math.Cos(heading - 0.4), Math.Sin(heading - 0.4));
        var tugPose = new Pose2d(0, 0, heading);
        tugPose = tugPose with
        {
            X = hitch.X + vehicle.TugInfo.HitchOffset * tugPose.CosTheta,
            Y = hitch.Y + vehicle.TugInfo.HitchOffset * tugPose.SinTheta
        };

        var state = vehicle.Connect(tugPose, aircraftPose);
        var pose = vehicle.GetAircraftPose(state);

        Assert.Equal(heading, state.TugPose.Theta);
        Assert.Equal(aircraftPose.X, pose.X, 1e-12);
        Assert.Equal(aircraftPose.Y, pose.Y, 1e-12);
        // The same heading, up to whole turns.
        Assert.Equal(
            0,
            Math.IEEERemainder(pose.Theta - aircraftPose.Theta, Math.Tau),
            1e-12);
        Assert.InRange(state.TowingAngle, -Math.PI, Math.PI);
        Assert.InRange(state.TowbarAngle, -Math.PI, Math.PI);
    }

    [Theory]
    [InlineData(0, true)]
    [InlineData(99.9, true)]
    [InlineData(-99.9, true)]
    [InlineData(100.1, false)]
    [InlineData(-120, false)]
    [InlineData(370, true)]
    public void AreArticulationAnglesWithinLimits_TowingAngle_ComparesWithItsMax(
        double towingAngle,
        bool expected)
    {
        var vehicle = Playground.CreateArticulatedVehicle("lektro_ap8800sda_ez");

        var isWithinLimits = vehicle.AreArticulationAnglesWithinLimits(
            new(default, towingAngle * Degree));

        Assert.Equal(expected, isWithinLimits);
    }

    [Theory]
    [InlineData(60, true)]
    [InlineData(-60, true)]
    [InlineData(60.5, false)]
    public void AreArticulationAnglesWithinLimits_TowbarAngle_ComparesWithItsMax(
        double towbarAngle,
        bool expected)
    {
        var vehicle = Playground.CreateArticulatedVehicle("eagle_ett_12");

        var isWithinLimits = vehicle.AreArticulationAnglesWithinLimits(
            new(default, 0, towbarAngle * Degree));

        Assert.Equal(expected, isWithinLimits);
    }

    [Fact]
    public void LimitYawRate_WithinLimits_KeepsTheYawRate()
    {
        var vehicle = Playground.CreateArticulatedVehicle("lektro_ap8800sda_ez");

        var yawRate = vehicle.LimitYawRate(default, 0.1, 1, 0.3);

        Assert.Equal(0.3, yawRate);
    }

    [Theory]
    [InlineData(-2, 5, 2)]
    [InlineData(1, -5, -1)]
    [InlineData(0, 1, 0)]
    public void LimitYawRate_AckermannTug_KeepsWithinItsMaxCurvature(
        double speed,
        double yawRate,
        double expectedCurvatures)
    {
        var vehicle = Playground.CreateArticulatedVehicle("lektro_ap8800sda_ez");

        var enforced = vehicle.LimitYawRate(default, 0.1, speed, yawRate);

        Assert.Equal(expectedCurvatures * vehicle.TugInfo.MaxCurvature, enforced);
    }

    [Theory]
    [InlineData(1, 0)]
    [InlineData(-1, -1)]
    public void LimitYawRate_RotatingInPlaceAtTheTowingLimit_TurnsOnlyBack(
        double yawRate,
        double expected)
    {
        var vehicle = Playground.CreateArticulatedVehicle("mototok_twin_7500_ng");
        var state = new ArticulatedVehicleState(
            default,
            vehicle.AircraftInfo.MaxTowingAngle);

        var enforced = vehicle.LimitYawRate(state, 0.1, 0, yawRate);

        Assert.Equal(expected, enforced);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez", 1, 1)]
    [InlineData("lektro_ap8800sda_ez", -1, 0)]
    [InlineData("mototok_twin_7500_ng", -1, 0)]
    public void LimitYawRate_DrivingIntoTheTowingLimit_HoldsItThere(
        string tugName,
        double speed,
        double curvatures)
    {
        // Forward at full lock, or reversing straight into a jackknife.
        var vehicle = Playground.CreateArticulatedVehicle(tugName);
        var curvature = double.IsFinite(vehicle.TugInfo.MaxCurvature)
            ? curvatures * vehicle.TugInfo.MaxCurvature
            : curvatures;
        var state = new ArticulatedVehicleState(default, 30 * Degree);

        for (var stepIndex = 0; stepIndex < 2000; stepIndex++)
        {
            var yawRate = vehicle.LimitYawRate(
                state, 0.05, speed, curvature * speed);
            Assert.True(yawRate.HasValue);
            var enforced = yawRate.GetValueOrDefault();
            state = vehicle.Propagate(
                state, 0.05, speed, enforced, enforced, enforced);
            Assert.True(vehicle.AreArticulationAnglesWithinLimits(state));
        }

        Assert.Equal(
            vehicle.AircraftInfo.MaxTowingAngle,
            Math.Abs(state.TowingAngle),
            1e-3);
    }

    [Fact]
    public void PropagateWithinLimits_PushedPastTheTowingLimit_StopsWithinIt()
    {
        var vehicle = new ArticulatedVehicle(
            Playground.LoadTug("lektro_ap8800sda_ez").Info,
            Playground.LoadAircraft("cessna_172").Info);

        var state = vehicle.PropagateWithinLimits(
            new(default, 0.145), length: -2.79, turnAngle: 0.275);

        Assert.True(vehicle.AreArticulationAnglesWithinLimits(state));
        Assert.Equal(
            vehicle.AircraftInfo.MaxTowingAngle, state.TowingAngle, 0.05);
    }

    [Fact]
    public void PropagateWithinLimits_PulledFromPastTheTowingLimit_TurnsBack()
    {
        var vehicle = new ArticulatedVehicle(
            Playground.LoadTug("lektro_ap8800sda_ez").Info,
            Playground.LoadAircraft("pilatus_pc_24").Info);

        var state = vehicle.PropagateWithinLimits(
            new(default, 1.2), length: 3, turnAngle: 0);

        Assert.InRange(state.TowingAngle, 0, vehicle.AircraftInfo.MaxTowingAngle);
        Assert.Equal(3, state.TugPose.X, 1e-9);
    }

    [Fact]
    public void Propagate_TowingAngleThroughNinetyDegrees_StaysFinite()
    {
        // At the differential-drive tug's tightest turns the towing angle has no
        // steady value, so it sweeps past 90 degrees, where the towed gear's
        // curvature, tan of the angle over the wheelbase, has a pole.
        var vehicle = Playground.CreateArticulatedVehicle("mototok_twin_7500_ng");

        var states = Drive(vehicle, 12, 0.01, _ => 0.385);

        Assert.True(states[^1].TowingAngle > 100 * Degree);
        Assert.All(states, state => Assert.True(double.IsFinite(state.TowingAngle)));
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez", 1)]
    [InlineData("lektro_ap8800sda_ez", -1)]
    [InlineData("mototok_twin_7500_ng", 1)]
    [InlineData("mototok_twin_7500_ng", -1)]
    [InlineData("eagle_ett_12", 1)]
    [InlineData("eagle_ett_12", -1)]
    public void Propagate_WavingPath_RollsEveryTowedAxleWithoutSlip(
        string tugName,
        double direction)
    {
        const double Step = 0.01;
        var vehicle = Playground.CreateArticulatedVehicle(tugName);

        // Stopped short of a jackknife, which reversing leads to.
        var states = Drive(vehicle, 40, Step, Wave(0.25, 15), direction)
            .TakeWhile(state => Math.Abs(state.TowingAngle) < 170 * Degree
                && Math.Abs(state.TowbarAngle) < 170 * Degree)
            .ToList();

        // The speed across each axle's heading, per unit tug speed, by central
        // differences. A towbar's axle is the towed gear.
        var maxSideSpeed = 0.0;
        for (var stateIndex = 1; stateIndex < states.Count - 1; stateIndex++)
        {
            var before = vehicle.GetAircraftPose(states[stateIndex - 1]);
            var after = vehicle.GetAircraftPose(states[stateIndex + 1]);
            var aircraftPose = vehicle.GetAircraftPose(states[stateIndex]);
            maxSideSpeed = Math.Max(maxSideSpeed, Math.Abs(GetSideSpeed(
                aircraftPose.Theta,
                new Point2d(before.X, before.Y),
                new Point2d(after.X, after.Y))));
            if (vehicle.TugInfo.TowbarLength is null)
                continue;

            maxSideSpeed = Math.Max(maxSideSpeed, Math.Abs(GetSideSpeed(
                states[stateIndex].TugPose.Theta - states[stateIndex].TowbarAngle,
                GetTowedGear(vehicle, states[stateIndex - 1]),
                GetTowedGear(vehicle, states[stateIndex + 1]))));
        }

        Assert.True(states.Count > 1000);
        Assert.InRange(maxSideSpeed, 0, 1e-4);

        double GetSideSpeed(double heading, Point2d before, Point2d after)
            => Point2d.Cross(
                new Point2d(Math.Cos(heading), Math.Sin(heading)),
                (after - before) / (2 * Step));
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("mototok_twin_7500_ng")]
    [InlineData("eagle_ett_12")]
    public void Propagate_ConstantCurvature_SettlesOnTheClosedFormRadius(
        string tugName)
    {
        // Each axle circles the tug's center at the root of the leading
        // radius squared, plus the hitch offset squared, minus the length
        // squared.
        const double Curvature = 0.06;
        var vehicle = Playground.CreateArticulatedVehicle(tugName);
        var radius = 1 / Curvature;
        if (vehicle.TugInfo.TowbarLength is { } towbarLength)
            radius = Math.Sqrt(radius * radius
                + vehicle.TugInfo.HitchOffset * vehicle.TugInfo.HitchOffset
                - towbarLength * towbarLength);
        var hitchOffset = vehicle.TugInfo.TowbarLength is null
            ? vehicle.TugInfo.HitchOffset
            : 0;
        var wheelbase = vehicle.AircraftInfo.Wheelbase;
        var expectedRadius = Math.Sqrt(radius * radius
            + hitchOffset * hitchOffset
            - wheelbase * wheelbase);

        var state = Drive(vehicle, 800, 0.05, _ => Curvature)[^1];

        var tugPose = state.TugPose;
        var center = new Point2d(
            tugPose.X - tugPose.SinTheta / Curvature,
            tugPose.Y + tugPose.CosTheta / Curvature);
        var aircraftPose = vehicle.GetAircraftPose(state);
        Assert.Equal(
            expectedRadius,
            Point2d.Distance(new(aircraftPose.X, aircraftPose.Y), center),
            1e-6);
    }

    [Fact]
    public void Propagate_ZeroHitchOffset_CurvesAircraftByTanOfTowingAngle()
    {
        // With the hitch on the tug's base link, the aircraft is a car steered
        // at the towing angle, its curvature tan of that over the wheelbase.
        const double Step = 0.001;
        var vehicle = Playground.CreateArticulatedVehicle("mototok_twin_7500_ng");
        var wheelbase = vehicle.AircraftInfo.Wheelbase;

        var states = Drive(vehicle, 40, Step, Wave(0.25, 15));

        var maxCurvatureError = 0.0;
        for (var stateIndex = 1; stateIndex < states.Count - 1; stateIndex++)
        {
            var towingAngle = states[stateIndex].TowingAngle;
            if (Math.Abs(Math.Cos(towingAngle)) < 0.2)
                continue;

            var before = vehicle.GetAircraftPose(states[stateIndex - 1]);
            var after = vehicle.GetAircraftPose(states[stateIndex + 1]);
            var distance = Math.Sign(Math.Cos(towingAngle)) * Point2d.Distance(
                new(before.X, before.Y),
                new(after.X, after.Y));
            maxCurvatureError = Math.Max(
                maxCurvatureError,
                Math.Abs((after.Theta - before.Theta) / distance
                    - Math.Tan(towingAngle) / wheelbase));
        }

        Assert.InRange(maxCurvatureError, 0, 1e-6);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("mototok_twin_7500_ng")]
    [InlineData("eagle_ett_12")]
    public void Propagate_ForwardThenBackAlongThePath_ReturnsToTheStart(
        string tugName)
    {
        const double Length = 40;
        var vehicle = Playground.CreateArticulatedVehicle(tugName);
        var curvature = Wave(0.2, 17);

        var end = Drive(vehicle, Length, 0.05, curvature)[^1];
        var start = Drive(
            vehicle,
            Length,
            0.05,
            distance => curvature(Length - distance),
            direction: -1,
            start: end)[^1];

        Assert.Equal(0, start.TugPose.X, 1e-6);
        Assert.Equal(0, start.TugPose.Y, 1e-6);
        Assert.Equal(0, start.TowingAngle, 1e-6);
        Assert.Equal(0, start.TowbarAngle, 1e-6);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("eagle_ett_12")]
    public void Propagate_HalfMeterSteps_StaysWithinHalfAMillimeterOfFineSteps(
        string tugName)
    {
        var vehicle = Playground.CreateArticulatedVehicle(tugName);
        var curvature = Wave(0.3, 10);

        var fine = vehicle.GetAircraftPose(
            Drive(vehicle, 20, 0.0005, curvature)[^1]);
        var coarse = vehicle.GetAircraftPose(
            Drive(vehicle, 20, 0.5, curvature)[^1]);

        Assert.InRange(
            Point2d.Distance(new(fine.X, fine.Y), new(coarse.X, coarse.Y)),
            0,
            0.0005);
    }

    [Fact]
    public void Propagate_PivotAboutZeroHitchOffset_LeavesTheAircraftInPlace()
    {
        var vehicle = Playground.CreateArticulatedVehicle("mototok_twin_7500_ng");
        var state = new ArticulatedVehicleState(new Pose2d(3, -2, 0.4), 0.1);

        var pivoted = vehicle.Propagate(state, Math.PI / 2, 0, 1, 1, 1);

        var before = vehicle.GetAircraftPose(state);
        var after = vehicle.GetAircraftPose(pivoted);
        Assert.Equal(before.X, after.X, 1e-12);
        Assert.Equal(before.Y, after.Y, 1e-12);
        Assert.Equal(before.Theta, after.Theta, 1e-12);
        Assert.Equal(state.TowingAngle + Math.PI / 2, pivoted.TowingAngle, 1e-12);
    }

    [Fact]
    public void GetAircraftPose_StraightTowbar_IsTheChainsLengthBehindTheTug()
    {
        var vehicle = Playground.CreateArticulatedVehicle("eagle_ett_12");

        var aircraftPose = vehicle.GetAircraftPose(default);

        Assert.Equal(
            -(vehicle.TugInfo.HitchOffset
                + vehicle.TugInfo.TowbarLength!.Value
                + vehicle.AircraftInfo.Wheelbase),
            aircraftPose.X,
            1e-12);
        Assert.Equal(0, aircraftPose.Y, 1e-12);
        Assert.Equal(0, aircraftPose.Theta, 1e-12);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("mototok_twin_7500_ng")]
    [InlineData("eagle_ett_12")]
    public void GetSteadyState_DrivenAtItsYawRate_KeepsItsAngles(string tugName)
    {
        var vehicle = Playground.CreateArticulatedVehicle(tugName);
        var state = vehicle.GetSteadyState(30 * Degree);
        var yawRate = vehicle.ComputeYawRate(vehicle.GetHitchAngle(state), 1, 0);

        var driven = vehicle.Propagate(state, 5, 1, yawRate, yawRate, yawRate);

        Assert.Equal(30 * Degree, driven.TowingAngle, 1e-12);
        Assert.Equal(state.TowbarAngle, driven.TowbarAngle, 1e-12);
    }

    [Theory]
    [InlineData("lektro_ap8800sda_ez")]
    [InlineData("mototok_twin_7500_ng")]
    [InlineData("eagle_ett_12")]
    public void ComputeYawRate_HitchAngleRate_ChangesTheHitchAngleAtIt(
        string tugName)
    {
        const double Duration = 1e-4;
        var vehicle = Playground.CreateArticulatedVehicle(tugName);
        var state = vehicle.GetSteadyState(30 * Degree);
        var hitchAngle = vehicle.GetHitchAngle(state);

        var yawRate = vehicle.ComputeYawRate(hitchAngle, 1, 0.2);
        var driven = vehicle.Propagate(
            state, Duration, 1, yawRate, yawRate, yawRate);

        Assert.Equal(
            0.2,
            (vehicle.GetHitchAngle(driven) - hitchAngle) / Duration,
            1e-4);
        Assert.Equal(
            0.2,
            vehicle.ComputeHitchAngleRate(hitchAngle, 1, yawRate),
            1e-12);
    }

    [Fact]
    public void ScaleLimits_Factor_KeepsThatShareOfEachLimit()
    {
        var vehicle = Playground.CreateArticulatedVehicle("eagle_ett_12");
        var (tugInfo, aircraftInfo) = (vehicle.TugInfo, vehicle.AircraftInfo);

        var scaled = vehicle.ScaleLimits(0.8);

        Assert.Equal(0.8 * tugInfo.MaxSteerAngle, scaled.TugInfo.MaxSteerAngle);
        Assert.Equal(0.8 * tugInfo.MaxTowbarAngle, scaled.TugInfo.MaxTowbarAngle);
        Assert.Equal(
            0.8 * aircraftInfo.MaxTowingAngle,
            scaled.AircraftInfo.MaxTowingAngle);
        Assert.Equal(tugInfo.Wheelbase, scaled.TugInfo.Wheelbase);
        Assert.Equal(
            vehicle.GetAircraftPose(default),
            scaled.GetAircraftPose(default));
    }

    [Fact]
    public void CreateFromPoses_HeadingsAFullTurnApart_IsInLine()
    {
        var state = ArticulatedVehicleState.CreateFromPoses(
            new(0, 0, Math.Tau), aircraftPose: default);

        Assert.Equal(0, state.TowingAngle, 1e-9);
    }

    [Fact]
    public void Transform_StateInAFrame_CarriesTheAircraftWithIt()
    {
        var vehicle = Playground.CreateArticulatedVehicle("eagle_ett_12");
        var state = new ArticulatedVehicleState(new(1, 2, 0.3), 0.4, -0.5);
        var frame = new Pose2d(3, -4, 2.5);

        var transformed = state.Transform(frame);

        AssertEqual(
            frame.TransformPose(vehicle.GetAircraftPose(state)),
            vehicle.GetAircraftPose(transformed));
    }

    [Fact]
    public void Mirror_BentState_MirrorsTheAircraft()
    {
        var vehicle = Playground.CreateArticulatedVehicle("eagle_ett_12");
        var state = new ArticulatedVehicleState(new(1, 2, 0.3), 0.4, -0.5);

        var mirrored = state.Mirror();

        AssertEqual(
            vehicle.GetAircraftPose(state).Mirror(),
            vehicle.GetAircraftPose(mirrored));
    }

    private static void AssertEqual(Pose2d expected, Pose2d actual)
    {
        Assert.Equal(expected.X, actual.X, 1e-12);
        Assert.Equal(expected.Y, actual.Y, 1e-12);
        Assert.Equal(expected.Theta, actual.Theta, 1e-12);
    }

    // A curvature varying as a sine of the distance travelled.
    private static Func<double, double> Wave(double amplitude, double period)
        => distance => amplitude * Math.Sin(2 * Math.PI * distance / period);

    // Drives along a curvature profile at unit speed, backward when direction
    // is -1, from start or else the straight configuration at the origin, and
    // returns every configuration.
    private static List<ArticulatedVehicleState> Drive(
        ArticulatedVehicle vehicle,
        double length,
        double step,
        Func<double, double> curvature,
        double direction = 1,
        ArticulatedVehicleState start = default)
    {
        List<ArticulatedVehicleState> states = [start];
        var stepCount = (int)Math.Round(length / step);
        for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
        {
            var distance = stepIndex * step;
            states.Add(vehicle.Propagate(
                states[^1],
                step,
                direction,
                direction * curvature(distance),
                direction * curvature(distance + step / 2),
                direction * curvature(distance + step)));
        }
        return states;
    }

    // The towed gear, at the aircraft's wheelbase ahead of its axle.
    private static Point2d GetTowedGear(
        ArticulatedVehicle vehicle,
        ArticulatedVehicleState state)
        => vehicle.GetAircraftPose(state)
            .TransformPoint(new(vehicle.AircraftInfo.Wheelbase, 0));
}
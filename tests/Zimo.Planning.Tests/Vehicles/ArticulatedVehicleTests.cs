using Zimo.Assets;
using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests.Vehicles;

public class ArticulatedVehicleTests
{
    private const double Degree = Math.PI / 180;

    [Theory]
    [InlineData("front-steer-towbarless-a320")]
    [InlineData("differential-drive-towbarless-a320")]
    [InlineData("front-steer-towbar-a320")]
    public void Constructor_PlaygroundVehicle_DoesNotThrow(string id)
        => Assert.Null(Record.Exception(
            () => Playground.Load().CreateArticulatedVehicle(id)));

    [Fact]
    public void Constructor_LandingGearWithoutWheelbase_Throws()
        => Assert.Throws<ArgumentException>(() => new ArticulatedVehicle(
            Playground.Load().Tugs["differential-drive-towbarless"],
            default(LandingGear),
            maxTowingAngle: 95));

    [Fact]
    public void Constructor_ZeroTowingAngle_Throws()
    {
        var playground = Playground.Load();

        Assert.Throws<ArgumentOutOfRangeException>(() => new ArticulatedVehicle(
            playground.Tugs["differential-drive-towbarless"],
            playground.Aircraft["a320-200"].LandingGear,
            maxTowingAngle: 0));
    }

    [Fact]
    public void Constructor_TowbarOnTowbarlessTug_Throws()
    {
        var playground = Playground.Load();
        var (landingGear, maxTowingAngle) = playground.Aircraft["a320-200"];

        Assert.Throws<ArgumentException>(() => new ArticulatedVehicle(
            playground.Tugs["front-steer-towbarless"],
            landingGear,
            maxTowingAngle,
            towbarLength: 5.2));
    }

    [Fact]
    public void Constructor_TowbarTugWithoutTowbar_Throws()
    {
        var playground = Playground.Load();
        var (landingGear, maxTowingAngle) = playground.Aircraft["a320-200"];

        Assert.Throws<ArgumentException>(() => new ArticulatedVehicle(
            playground.Tugs["front-steer-towbar"],
            landingGear,
            maxTowingAngle));
    }

    [Theory]
    [InlineData("front-steer-towbarless-a320")]
    [InlineData("differential-drive-towbarless-a320")]
    [InlineData("front-steer-towbar-a320")]
    public void Couple_TugNearTheTowedGear_KeepsItsHeadingAndTheAircraft(
        string id)
    {
        var vehicle = Playground.Load().CreateArticulatedVehicle(id);
        var aircraftPose = new Pose2d(3, -4, 2.5);
        var towedGear = aircraftPose.TransformPoint(
            new(vehicle.LandingGear.Wheelbase, 0));
        // The hitch 0.3 m off the gear, or off the towbar's reach, and the tug
        // turned past pi from the aircraft.
        var heading = aircraftPose.Theta + 3.5;
        var hitch = towedGear + ((vehicle.TowbarLength ?? 0) + 0.3)
            * new Point2d(Math.Cos(heading - 0.4), Math.Sin(heading - 0.4));
        var tugPose = new Pose2d(0, 0, heading);
        tugPose = tugPose with
        {
            X = hitch.X + vehicle.Tug.HitchOffset * tugPose.CosTheta,
            Y = hitch.Y + vehicle.Tug.HitchOffset * tugPose.SinTheta
        };

        var state = vehicle.Couple(tugPose, aircraftPose);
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
    [InlineData(95, true)]
    [InlineData(-95, true)]
    [InlineData(95.1, false)]
    [InlineData(-120, false)]
    [InlineData(370, true)]
    public void IsWithinLimits_TowingAngle_ComparesWithTheMaxTowingAngle(
        double towingAngle,
        bool expected)
    {
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("front-steer-towbarless-a320");

        var isWithinLimits = vehicle.IsWithinLimits(
            new(default, towingAngle * Degree));

        Assert.Equal(expected, isWithinLimits);
    }

    [Theory]
    [InlineData(80, true)]
    [InlineData(-80, true)]
    [InlineData(80.5, false)]
    public void IsWithinLimits_TowbarAngle_ComparesWithTheTugsMaxTowbarAngle(
        double towbarAngle,
        bool expected)
    {
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("front-steer-towbar-a320");

        var isWithinLimits = vehicle.IsWithinLimits(
            new(default, 0, towbarAngle * Degree));

        Assert.Equal(expected, isWithinLimits);
    }

    [Fact]
    public void EnforceLimits_WithinLimits_KeepsTheYawRate()
    {
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("front-steer-towbarless-a320");

        var yawRate = vehicle.EnforceLimits(default, 0.1, 1, 0.3);

        Assert.Equal(0.3, yawRate);
    }

    [Theory]
    [InlineData(-2, 5, 2)]
    [InlineData(1, -5, -1)]
    [InlineData(0, 1, 0)]
    public void EnforceLimits_AckermannTug_KeepsWithinItsMaxCurvature(
        double speed,
        double yawRate,
        double expectedCurvatures)
    {
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("front-steer-towbarless-a320");

        var enforced = vehicle.EnforceLimits(default, 0.1, speed, yawRate);

        Assert.Equal(expectedCurvatures * vehicle.Tug.MaxCurvature, enforced);
    }

    [Theory]
    [InlineData(1, 0)]
    [InlineData(-1, -1)]
    public void EnforceLimits_RotatingInPlaceAtTheTowingLimit_TurnsOnlyBack(
        double yawRate,
        double expected)
    {
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("differential-drive-towbarless-a320");
        var state = new ArticulatedVehicleState(default, 95 * Degree);

        var enforced = vehicle.EnforceLimits(state, 0.1, 0, yawRate);

        Assert.Equal(expected, enforced);
    }

    [Theory]
    [InlineData("front-steer-towbarless-a320", 1, 1)]
    [InlineData("front-steer-towbarless-a320", -1, 0)]
    [InlineData("differential-drive-towbarless-a320", -1, 0)]
    public void EnforceLimits_DrivingIntoTheTowingLimit_HoldsItThere(
        string id,
        double speed,
        double curvatures)
    {
        // Forward at full lock, or reversing straight into a jackknife.
        var vehicle = Playground.Load().CreateArticulatedVehicle(id);
        var curvature = double.IsFinite(vehicle.Tug.MaxCurvature)
            ? curvatures * vehicle.Tug.MaxCurvature
            : curvatures;
        var state = new ArticulatedVehicleState(default, 30 * Degree);

        for (var stepIndex = 0; stepIndex < 2000; stepIndex++)
        {
            var yawRate = vehicle.EnforceLimits(
                state, 0.05, speed, curvature * speed);
            Assert.True(yawRate.HasValue);
            var enforced = yawRate.GetValueOrDefault();
            state = vehicle.Propagate(
                state, 0.05, speed, enforced, enforced, enforced);
            Assert.True(vehicle.IsWithinLimits(state));
        }

        Assert.Equal(95 * Degree, Math.Abs(state.TowingAngle), 1e-3);
    }

    [Fact]
    public void Propagate_TowingAngleThroughNinetyDegrees_StaysFinite()
    {
        // At the differential-drive tug's tightest turns the towing angle has no
        // steady value, so it sweeps past 90 degrees, where the towed gear's
        // curvature, tan of the angle over the wheelbase, has a pole.
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("differential-drive-towbarless-a320");

        var states = Drive(vehicle, 12, 0.01, _ => 0.385);

        Assert.True(states[^1].TowingAngle > 100 * Degree);
        Assert.All(states, state => Assert.True(double.IsFinite(state.TowingAngle)));
    }

    [Theory]
    [InlineData("front-steer-towbarless-a320", 1)]
    [InlineData("front-steer-towbarless-a320", -1)]
    [InlineData("differential-drive-towbarless-a320", 1)]
    [InlineData("differential-drive-towbarless-a320", -1)]
    [InlineData("front-steer-towbar-a320", 1)]
    [InlineData("front-steer-towbar-a320", -1)]
    public void Propagate_WavingPath_RollsEveryTowedAxleWithoutSlip(
        string id,
        double direction)
    {
        const double Step = 0.01;
        var vehicle = Playground.Load().CreateArticulatedVehicle(id);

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
            if (vehicle.TowbarLength is null)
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
    [InlineData("front-steer-towbarless-a320")]
    [InlineData("differential-drive-towbarless-a320")]
    [InlineData("front-steer-towbar-a320")]
    public void Propagate_ConstantCurvature_SettlesOnTheClosedFormRadius(string id)
    {
        // Each axle circles the tug's center at the root of the leading
        // radius squared, plus the hitch offset squared, minus the length
        // squared.
        const double Curvature = 0.06;
        var vehicle = Playground.Load().CreateArticulatedVehicle(id);
        var radius = 1 / Curvature;
        if (vehicle.TowbarLength is { } towbarLength)
            radius = Math.Sqrt(radius * radius
                + vehicle.Tug.HitchOffset * vehicle.Tug.HitchOffset
                - towbarLength * towbarLength);
        var hitchOffset = vehicle.TowbarLength is null
            ? vehicle.Tug.HitchOffset
            : 0;
        var wheelbase = vehicle.LandingGear.Wheelbase;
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
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("differential-drive-towbarless-a320");
        var wheelbase = vehicle.LandingGear.Wheelbase;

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
    [InlineData("front-steer-towbarless-a320")]
    [InlineData("differential-drive-towbarless-a320")]
    [InlineData("front-steer-towbar-a320")]
    public void Propagate_ForwardThenBackAlongThePath_ReturnsToTheStart(string id)
    {
        const double Length = 40;
        var vehicle = Playground.Load().CreateArticulatedVehicle(id);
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
    [InlineData("front-steer-towbarless-a320")]
    [InlineData("front-steer-towbar-a320")]
    public void Propagate_HalfMeterSteps_StaysWithinHalfAMillimeterOfFineSteps(
        string id)
    {
        var vehicle = Playground.Load().CreateArticulatedVehicle(id);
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
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("differential-drive-towbarless-a320");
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
        var vehicle = Playground.Load()
            .CreateArticulatedVehicle("front-steer-towbar-a320");

        var aircraftPose = vehicle.GetAircraftPose(default);

        Assert.Equal(
            -(vehicle.Tug.HitchOffset
                + vehicle.TowbarLength!.Value
                + vehicle.LandingGear.Wheelbase),
            aircraftPose.X,
            1e-12);
        Assert.Equal(0, aircraftPose.Y, 1e-12);
        Assert.Equal(0, aircraftPose.Theta, 1e-12);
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
            .TransformPoint(new(vehicle.LandingGear.Wheelbase, 0));
}
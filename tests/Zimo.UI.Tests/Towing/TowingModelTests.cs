using Zimo.Core.Numerics;
using Zimo.Planning.Vehicles;
using Zimo.UI.Towing;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Tests.Towing;

public class TowingModelTests
{
    private const double Degree = Math.PI / 180;

    public static TheoryData<string, string> TugsAndAircraft
    {
        get
        {
            TheoryData<string, string> pairs = [];
            foreach (var tugName in (string[])
                ["lektro_ap8800sda_ez", "mototok_twin_7500_ng", "eagle_ett_12"])
                foreach (var aircraftName in (string[])
                [
                    "cessna_172",
                    "dassault_falcon_7x",
                    "pilatus_pc_24",
                    "piper_pa_23_250"
                ])
                    pairs.Add(tugName, aircraftName);
            return pairs;
        }
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void CoupleTugs_TugNearTheTowedGear_HoldsItWithItsParts(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName, 10 * Degree, 20 * Degree);
        var aircraft = tow.Scene["aircraft"];
        tow.LoadModels();

        tow.MoveTug(new(0.2, 0.2));

        Assert.Equal(aircraft, tow.Scene["aircraft"]);
        Assert.InRange(tow.HoldError, 0, 1e-9);
        AssertEqual(
            tow.Scene["tug"].Box.Pose, tow.Scene["tug/collider"].Box.Pose);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void CoupleTugs_TugPulledAway_LetsGo(string tugName, string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);
        tow.LoadModels();

        tow.MoveTug(new(0.4, 0.4));

        Assert.Equal(0.4 * Math.Sqrt(2), tow.HoldError, 1e-9);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void CoupleTugs_ModelsLoadingOnReload_MovesNothing(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName, 10 * Degree, 20 * Degree);
        BoxPrimitive[] savedBoxes = [.. tow.Scene.Boxes];

        tow.Scene.ApplyRules();
        Assert.Equal(savedBoxes, tow.Scene.Boxes);
        tow.LoadAircraftModel();
        Assert.Equal(savedBoxes, tow.Scene.Boxes);
        tow.LoadTugModel();
        Assert.InRange(tow.HoldError, 0, 1e-9);
        Assert.Equal(savedBoxes, tow.Scene.Boxes);
    }

    [Theory]
    [InlineData(79, 0x89939f)]
    [InlineData(81, 0xc45348)]
    public void CoupleTugs_TowbarPastItsMaxAngle_TurnsRed(double angle, uint color)
    {
        var tow = new Tow(
            "eagle_ett_12", "cessna_172", towbarAngle: angle * Degree);

        tow.LoadModels();

        Assert.Equal(color, tow.Scene["tug/towbar"].Style.Color);
    }

    [Fact]
    public void GetDriveHandle_VehicleOrItsPart_IsItsTugs()
    {
        var tow = new Tow("mototok_twin_7500_ng", "cessna_172", 10 * Degree);
        Assert.Null(tow.Towing.GetDriveHandle(tow.Scene, "tug"));

        tow.LoadModels();

        var handle = tow.Towing.GetDriveHandle(tow.Scene, "tug")!;
        Assert.Equal(handle, tow.Towing.GetDriveHandle(tow.Scene, "tug/collider"));
        Assert.Equal(handle, tow.Towing.GetDriveHandle(tow.Scene, "aircraft"));
        Assert.Null(tow.Towing.GetDriveHandle(tow.Scene, null));
        // What the Cessna's 30 degree towing limit leaves.
        Assert.Equal(-40, handle.MinAngle, 1e-3);
        Assert.Equal(20, handle.MaxAngle, 1e-3);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void Drive_TargetAhead_RollsBothStraight(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);
        tow.LoadModels();
        var (tugPose, aircraftPose) = (tow.TugPose, tow.AircraftPose);

        tow.Drive("aircraft", bearing: 0, pull: 2);

        AssertEqual(tugPose.MoveAlongArc(2, 0), tow.TugPose);
        AssertEqual(aircraftPose.MoveAlongArc(2, 0), tow.AircraftPose);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void Drive_TargetAside_TurnsWithinLimits(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);
        tow.LoadModels();
        var heading = tow.AircraftPose.Theta;

        for (var stepIndex = 0; stepIndex < 100; stepIndex++)
        {
            tow.Drive("tug", bearing: 85 * Degree, pull: 0.2);

            Assert.InRange(tow.HoldError, 0, 1e-9);
            Assert.True(
                tow.Vehicle.AreArticulationAnglesWithinLimits(tow.State));
        }
        Assert.True(tow.AircraftPose.Theta > heading);
    }

    // The rule that turns a target into an angle and a travel: the angle is
    // clamped to the range, and a target behind the handle only pushes.
    [Theory]
    [InlineData("mototok_twin_7500_ng", 30, 1, 30, 1)]
    [InlineData("mototok_twin_7500_ng", 89, 1, 89, 1)]
    [InlineData("mototok_twin_7500_ng", 91, 1, 0, 0)]
    [InlineData("mototok_twin_7500_ng", 180, -1, 0, -1)]
    [InlineData("lektro_ap8800sda_ez", -20, 1, -20, 1)]
    [InlineData("lektro_ap8800sda_ez", 20, -1, 20, -1)]
    [InlineData("lektro_ap8800sda_ez", 80, 1, 54.299, 1)]
    [InlineData("lektro_ap8800sda_ez", 170, 1, 54.299, 0)]
    [InlineData("eagle_ett_12", 20, 1, 20, 1)]
    [InlineData("cessna_172", 20, 1, 20, 1)]
    [InlineData("cessna_172", -60, 1, -30, 1)]
    [InlineData("cessna_172", -150, 1, -30, 0)]
    public void Drive_VehicleAlone_FollowsTheTarget(
        string name,
        double bearing,
        double pull,
        double expectedAngle,
        double expectedTravel)
    {
        var isAircraft = name == "cessna_172";
        var tow = isAircraft
            ? new Tow("lektro_ap8800sda_ez", name)
            : new Tow(name, "cessna_172");
        tow.LoadModels();
        tow.Scene.Remove(isAircraft ? "tug" : "aircraft");
        var pose = isAircraft ? tow.AircraftPose : tow.TugPose;
        var angle = expectedAngle * Degree;
        var expectedPose = isAircraft
            ? pose.MoveAlongArc(
                expectedTravel * Math.Cos(angle),
                expectedTravel * Math.Sin(angle) / 1.651)
            : tow.Vehicle.TugInfo is { MotionModel: MotionModel.Ackermann } info
                ? pose.MoveAlongArc(
                    expectedTravel,
                    expectedTravel * info.ComputeCurvature(angle))
                : pose.MoveAlongArc(0, angle).MoveAlongArc(expectedTravel, 0);

        tow.Drive(isAircraft ? "aircraft" : "tug", bearing * Degree, pull);

        AssertEqual(expectedPose, isAircraft ? tow.AircraftPose : tow.TugPose);
    }

    private static void AssertEqual(Pose2d expected, Pose2d actual)
    {
        Assert.Equal(expected.X, actual.X, 1e-4);
        Assert.Equal(expected.Y, actual.Y, 1e-4);
        Assert.Equal(expected.Theta, actual.Theta, 1e-4);
    }

    // A saved scene of a tug that holds an aircraft's towed gear at these
    // articulation angles, before their models load.
    private sealed class Tow
    {
        // Off their models' frames, so taking one for the other shows.
        private static readonly Point2d TugBoundsCenter = new(0.3, -0.1);
        private static readonly Point2d AircraftBoundsCenter = new(-0.2, 0.15);

        private readonly VehicleDescription<TugInfo> _tug;
        private readonly VehicleDescription<AircraftInfo> _aircraft;

        public Tow(
            string tugName,
            string aircraftName,
            double towingAngle = 0,
            double towbarAngle = 0)
        {
            _tug = Load(tugName, VehicleDescriptionLoader.LoadTugDescription);
            _aircraft = Load(
                aircraftName, VehicleDescriptionLoader.LoadAircraftDescription);
            var tugPose = new Pose2d(3, -4, 0.7);
            if (_tug.Info.TowbarLength is not { } towbarLength)
                towbarAngle = 0;
            else
                Scene.SetBox(
                    "tug/towbar",
                    new Obb2d(
                        _tug.Info.GetTowbarPose(tugPose, towbarAngle),
                        towbarLength / 2,
                        0.075),
                    new VisualStyle(0x89939f, FillMode.Solid));
            var tugBox = Place(_tug, "tug", tugPose, TugBoundsCenter);
            Scene.SetBoxes(
                tugBox,
                tugBox with
                {
                    Id = "tug/collider",
                    Style = tugBox.Style with { Display = ModelDisplayMode.Prisms }
                },
                Place(
                    _aircraft,
                    "aircraft",
                    Vehicle.GetAircraftPose(new(tugPose, towingAngle, towbarAngle)),
                    AircraftBoundsCenter));
            Scene.AddRule(Towing.CoupleTugs);

            static VehicleDescription<TInfo> Load<TInfo>(
                string name,
                Func<string, string, VehicleDescription<TInfo>> load)
            {
                return load(
                    ReadResource("vehicle_info.param.yaml"),
                    ReadResource("vehicle.urdf"));

                string ReadResource(string fileName)
                {
                    using var reader = new StreamReader(
                        typeof(TowingModel).Assembly.GetManifestResourceStream(
                            $"{name}_description/{fileName}")!);
                    return reader.ReadToEnd();
                }
            }

            static BoxPrimitive Place<TInfo>(
                VehicleDescription<TInfo> description,
                string id,
                Pose2d pose,
                Point2d boundsCenter)
            {
                var modelPose = pose.TransformPose(description.VisualMeshOrigin);
                var (x, y) = modelPose.TransformPoint(boundsCenter);
                return new(
                    id,
                    new(new(x, y, modelPose.Theta), 2, 1),
                    Scene.DefaultStyle with
                    {
                        Model = new Uri(description.VisualMeshFilename)
                    });
            }
        }

        public Scene Scene { get; } = new();

        public TowingModel Towing { get; } = new();

        public ArticulatedVehicle Vehicle => new(_tug.Info, _aircraft.Info);

        public Pose2d TugPose
            => _tug.GetVehiclePose(Scene["tug"].GetModelPose(TugBoundsCenter));

        public Pose2d AircraftPose
            => _aircraft.GetVehiclePose(
                Scene["aircraft"].GetModelPose(AircraftBoundsCenter));

        public ArticulatedVehicleState State
        {
            get
            {
                var tugHeading = TugPose.Theta;
                var leadingHeading
                    = Scene.TryGetBox("tug/towbar", out var towbar)
                        ? towbar.Box.Pose.Theta
                        : tugHeading;
                return new(
                    TugPose,
                    leadingHeading - AircraftPose.Theta,
                    tugHeading - leadingHeading);
            }
        }

        /// <summary>How far the tug's hold is from the towed gear.</summary>
        public double HoldError
            => Point2d.Distance(
                _tug.Info.GetCouplingPoint(TugPose, State.TowbarAngle),
                _aircraft.Info.GetCouplingPoint(AircraftPose));

        public void LoadModels()
        {
            LoadAircraftModel();
            LoadTugModel();
        }

        public void LoadAircraftModel()
            => SetBoundsCenter(_aircraft.VisualMeshFilename, AircraftBoundsCenter);

        public void LoadTugModel()
            => SetBoundsCenter(_tug.VisualMeshFilename, TugBoundsCenter);

        public void MoveTug(Point2d offset)
            => Scene.SetBoxes(
            [
                .. Scene.Boxes
                    .Where(box => box.Id != "aircraft")
                    .Select(box => box with
                    {
                        Box = new(
                            box.Box.Pose with
                            {
                                X = box.Box.Pose.X + offset.X,
                                Y = box.Box.Pose.Y + offset.Y
                            },
                            box.Box.HalfLength,
                            box.Box.HalfWidth)
                    })
            ]);

        // Drags the handle's tip to a bearing from straight ahead, this far
        // past its length.
        public void Drive(string id, double bearing, double pull)
        {
            var handle = Towing.GetDriveHandle(Scene, id)!;
            var target = handle.Pose
                .MoveAlongArc(0, bearing)
                .MoveAlongArc(handle.Length + pull, 0);
            Towing.Drive(Scene, id, new(target.X, target.Y));
        }

        private void SetBoundsCenter(string url, Point2d boundsCenter)
        {
            Towing.SetBoundsCenter(url, boundsCenter);
            Scene.ApplyRules();
        }
    }
}
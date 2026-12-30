using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Planning.CollisionDetection;
using Zimo.Planning.Vehicles;
using Zimo.UI.Planning;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Tests.Planning;

public class PlanningSceneMonitorTests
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
    public void Update_TugNearTheTowedGear_HoldsItWithItsParts(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName, 10 * Degree, 20 * Degree);
        var aircraft = tow.Scene["aircraft"];

        tow.MoveTug(new(0.2, 0.2));

        Assert.Equal(aircraft, tow.Scene["aircraft"]);
        Assert.InRange(tow.HoldError, 0, 1e-9);
        AssertEqual(
            tow.Scene["tug"].Box.Pose,
            tow.Scene["tug/collider/prisms"].Box.Pose);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void Update_TugPulledAway_LetsGo(string tugName, string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);

        tow.MoveTug(new(0.4, 0.4));

        Assert.Equal(0.4 * Math.Sqrt(2), tow.HoldError, 1e-9);
    }

    [Fact]
    public void Update_TwoTowedGearsInReach_ConnectsToTheNearest()
    {
        var tow = new Tow("lektro_ap8800sda_ez", "cessna_172");
        var aircraft = tow.Scene["aircraft"];
        var pose = aircraft.Box.Pose;

        tow.Scene.SetBoxes(aircraft with
        {
            Id = "other",
            Box = new(
                new(pose.X + 0.3, pose.Y, pose.Theta),
                aircraft.Box.HalfLength,
                aircraft.Box.HalfWidth)
        });

        Assert.InRange(tow.HoldError, 0, 1e-9);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void Update_OtherTugInReach_ConnectsOnceTheTugLetsGo(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);
        tow.AddOtherTug(new(0.2, 0.2));
        BoxPrimitive[] savedBoxes = [.. tow.Scene.Boxes];
        var otherTug = tow.Scene["other_tug"];
        Assert.Equal(
            tow.Scene["tug"].Box.Pose.X + 0.2, otherTug.Box.Pose.X, 1e-9);

        // Farther than the other tug, but still in reach.
        tow.MoveTug(new(0.3, 0.3));
        Assert.InRange(tow.HoldError, 0, 1e-9);
        Assert.Equal(otherTug, tow.Scene["other_tug"]);

        tow.MoveTug(new(1, 1));
        Assert.True(tow.HoldError > 1);
        Assert.NotEqual(otherTug, tow.Scene["other_tug"]);

        // An undo, then a reload.
        tow.Scene.ReplaceBoxes(savedBoxes);
        Assert.Equal(savedBoxes, tow.Scene.Boxes);
        Assert.Equal(savedBoxes, Reload(savedBoxes, out _).Boxes);
    }

    [Fact]
    public void Update_TugAndAircraftCopiedInPlace_KeepTheirPairs()
    {
        var tow = new Tow("mototok_twin_7500_ng", "cessna_172");
        tow.Scene.SetBoxes(
        [
            .. tow.Scene.Boxes.Select(
                box => box with { Id = $"other_{box.Id}" })
        ]);
        var (tugPose, aircraftPose) = (tow.TugPose, tow.AircraftPose);

        tow.Drive("other_aircraft", 0, 2);

        Assert.Equal((tugPose, aircraftPose), (tow.TugPose, tow.AircraftPose));
        AssertEqual(
            tow.Scene["tug"].Box.Pose.MoveAlongArc(2, 0),
            tow.Scene["other_tug"].Box.Pose);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void Update_SavedScene_ReconnectsWithoutMovingAnything(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName, 10 * Degree, 20 * Degree);
        BoxPrimitive[] savedBoxes = [.. tow.Scene.Boxes];

        var scene = Reload(savedBoxes, out var monitor);

        Assert.Equal(savedBoxes, scene.Boxes);
        Assert.Equal(10 * Degree, tow.State.TowingAngle, 1e-9);
        Assert.Equal(
            tow.Vehicle.TugInfo.TowbarLength is null ? 0 : 20 * Degree,
            tow.State.TowbarAngle,
            1e-9);
        Assert.Equal(
            monitor.GetDriveHandle("tug"), monitor.GetDriveHandle("aircraft"));
    }

    [Theory]
    [InlineData(31, 59, new string[0])]
    [InlineData(-29, -61, new[] { "tug/towbar" })]
    [InlineData(29, 61, new[] { "tug/towbar" })]
    public void CheckTowbarLimits_TowbarPastItsMaxAngle_FindsIt(
        double towingDegrees,
        double towbarDegrees,
        string[] expectedIds)
    {
        var tow = new Tow(
            "eagle_ett_12",
            "cessna_172",
            towingDegrees * Degree,
            towbarDegrees * Degree);

        Assert.Equal(expectedIds, tow.Monitor.CheckTowbarLimits());
        tow.MoveTug(new(20, 0));
        Assert.Empty(tow.Monitor.CheckTowbarLimits());
    }

    [Fact]
    public void GetDriveHandle_VehicleOrItsPart_IsItsTugs()
    {
        var tow = new Tow("mototok_twin_7500_ng", "cessna_172", 10 * Degree);

        var handle = tow.Monitor.GetDriveHandle("tug")!.Value;
        Assert.Equal(handle, tow.Monitor.GetDriveHandle("tug/collider/prisms"));
        Assert.Equal(handle, tow.Monitor.GetDriveHandle("aircraft"));
        Assert.Null(tow.Monitor.GetDriveHandle(null));
        // What the Cessna's 30 degree towing limit leaves.
        Assert.Equal(-40 * Degree, handle.MinAngle, 1e-4);
        Assert.Equal(20 * Degree, handle.MaxAngle, 1e-4);
    }

    // The Mototok TWIN 7500's drive axle, as it has no steered one.
    [Theory]
    [InlineData("lektro_ap8800sda_ez", 2.342)]
    [InlineData("mototok_twin_7500_ng", 0)]
    [InlineData("eagle_ett_12", 1.143)]
    public void GetDriveHandle_Vehicle_StartsAtItsSteeredAxle(
        string tugName,
        double wheelbase)
    {
        var tow = new Tow(tugName, "cessna_172", 10 * Degree, 20 * Degree);

        AssertEqual(
            tow.TugPose.TransformPose(new(wheelbase, 0, 0)),
            tow.Monitor.GetDriveHandle("tug")!.Value.Pose);
        tow.Scene.Remove("tug");
        AssertEqual(
            tow.AircraftPose.TransformPose(new(1.651, 0, 0)),
            tow.Monitor.GetDriveHandle("aircraft")!.Value.Pose);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void Drive_StraightAhead_RollsBothStraight(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);
        var (tugPose, aircraftPose) = (tow.TugPose, tow.AircraftPose);

        tow.Drive("aircraft", 0, 2);

        AssertEqual(tugPose.MoveAlongArc(2, 0), tow.TugPose);
        AssertEqual(aircraftPose.MoveAlongArc(2, 0), tow.AircraftPose);
    }

    [Fact]
    public void Drive_ObjectWithTheTugsIdAsPrefix_StaysInPlace()
    {
        var tow = new Tow("lektro_ap8800sda_ez", "cessna_172");
        var neighbor = tow.Scene["tug"] with
        {
            Id = "tug2",
            Style = Scene.DefaultStyle
        };
        tow.Scene.SetBoxes(neighbor);

        tow.Drive("tug", 0, 2);

        Assert.Equal(neighbor, tow.Scene["tug2"]);
    }

    [Fact]
    public void Drive_AircraftStoredAFullTurnOn_KeepsItsTurn()
    {
        var tow = new Tow("lektro_ap8800sda_ez", "cessna_172");
        var aircraft = tow.Scene["aircraft"];
        var pose = aircraft.Box.Pose;
        tow.Scene.SetBoxes(aircraft with
        {
            Box = new(
                new(pose.X, pose.Y, pose.Theta + Math.Tau),
                aircraft.Box.HalfLength,
                aircraft.Box.HalfWidth)
        });

        tow.Drive("tug", 0, 1);

        Assert.Equal(
            pose.Theta + Math.Tau, tow.Scene["aircraft"].Box.Pose.Theta, 1e-9);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void Drive_ToTheSide_TurnsWithinLimits(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);
        var heading = tow.AircraftPose.Theta;

        for (var stepIndex = 0; stepIndex < 100; stepIndex++)
        {
            tow.Drive("tug", 85 * Degree, 0.2);

            Assert.InRange(tow.HoldError, 0, 1e-9);
            Assert.True(
                tow.Vehicle.AreArticulationAnglesWithinLimits(tow.State));
        }
        Assert.True(tow.AircraftPose.Theta > heading);
    }

    [Fact]
    public void Drive_OneLongPull_EndsWhereShortOnesDo()
    {
        var tow = new Tow("mototok_twin_7500_ng", "cessna_172", 20 * Degree);
        var shortTow = new Tow("mototok_twin_7500_ng", "cessna_172", 20 * Degree);

        tow.Drive("tug", 0, 2);
        for (var stepIndex = 0; stepIndex < 40; stepIndex++)
            shortTow.Drive("tug", 0, 0.05);

        AssertEqual(shortTow.AircraftPose, tow.AircraftPose);
    }

    [Fact]
    public void Drive_PushedAlongALimit_NeverSticks()
    {
        var tow = new Tow("lektro_ap8800sda_ez", "cessna_172");

        for (var stepIndex = 0; stepIndex < 40; stepIndex++)
        {
            var pose = tow.TugPose;

            tow.Drive("tug", 54 * Degree, -0.3);

            Assert.True(pose.InverseTransformPose(tow.TugPose).X < -0.1);
        }
    }

    [Theory]
    [InlineData("mototok_twin_7500_ng", null, 89, 1)]
    [InlineData("mototok_twin_7500_ng", null, 0, -1)]
    [InlineData("mototok_twin_7500_ng", null, 30, 0)]
    [InlineData("lektro_ap8800sda_ez", 2.342, -54, 1)]
    [InlineData("lektro_ap8800sda_ez", 2.342, 20, -1)]
    [InlineData("eagle_ett_12", 1.143, 20, 1)]
    [InlineData("cessna_172", 1.651, 20, 1)]
    [InlineData("cessna_172", 1.651, -30, -1)]
    public void Drive_VehicleAlone_FollowsItsMotionModel(
        string name,
        double? wheelbase,
        double degrees,
        double travel)
    {
        var isAircraft = name == "cessna_172";
        var tow = isAircraft
            ? new Tow("lektro_ap8800sda_ez", name)
            : new Tow(name, "cessna_172");
        tow.Scene.Remove(isAircraft ? "tug" : "aircraft");
        var pose = isAircraft ? tow.AircraftPose : tow.TugPose;
        var angle = degrees * Degree;
        // The steered axle rolls by the travel, at the angle.
        var expectedPose = wheelbase is null
            ? pose.MoveAlongArc(0, angle).MoveAlongArc(travel, 0)
            : pose.MoveAlongArc(
                travel * Math.Cos(angle),
                travel * Math.Sin(angle) / wheelbase.Value);

        tow.Drive(isAircraft ? "aircraft" : "tug", angle, travel);

        AssertEqual(expectedPose, isAircraft ? tow.AircraftPose : tow.TugPose);
    }

    [Theory]
    [MemberData(nameof(TugsAndAircraft))]
    public void CheckCollision_ConnectedTug_MayTouchOnlyItsTowedGear(
        string tugName,
        string aircraftName)
    {
        var tow = new Tow(tugName, aircraftName);
        tow.LoadColliders();
        Assert.Empty(tow.Monitor.CheckCollision());

        // A copy of the aircraft in its place, which the tug doesn't tow.
        tow.Scene.SetBoxes(
        [
            .. tow.Scene.Boxes
                .Where(box => box.Id.StartsWith("aircraft"))
                .Select(box => box with { Id = $"other_{box.Id}" })
        ]);

        // The hitch touches the copy, or the towbar's head.
        var indicesById = tow.Monitor.CheckCollision();
        Assert.Equal(
            [0],
            indicesById[tow.Vehicle.TugInfo.TowbarLength is null
                ? "tug/collider/prisms"
                : "tug/towbar/collider/prisms"]);
        Assert.Equal(3, indicesById.Count);
        Assert.Equal([0, 1], indicesById["aircraft/collider/prisms"]);
        Assert.Equal([0, 1], indicesById["other_aircraft/collider/prisms"]);
    }

    [Fact]
    public void Update_TugWithATowbar_DrawsItFromTheHitch()
    {
        var tow = new Tow("eagle_ett_12", "pilatus_pc_24", 0, 20 * Degree);

        tow.MoveTug(new(0.2, 0.2));

        var towbar = tow.Scene["tug/towbar"];
        AssertEqual(
            tow.Vehicle.TugInfo.GetTowbarPose(tow.TugPose, tow.State.TowbarAngle),
            towbar.GetModelPose());
        Assert.Equal(0.289, towbar.Box.HalfWidth);
        Assert.Equal(towbar.Box, tow.Scene["tug/towbar/collider/prisms"].Box);
    }

    [Fact]
    public void GetColliderCellSize_Towbar_IsFiner()
    {
        var tow = new Tow("eagle_ett_12", "cessna_172");
        tow.Scene.ApplyRules();

        Assert.Equal(0.01, GetCellSize("tug/towbar"));
        Assert.Equal(0.05, GetCellSize("tug"));
        Assert.Equal(0.05, GetCellSize("aircraft"));

        double GetCellSize(string id)
            => tow.Monitor.GetColliderCellSize(
                tow.Scene[id].Style.Model!.OriginalString);
    }

    [Fact]
    public void IsObstacle_ModelWithoutADescription_IsOne()
    {
        var tow = new Tow("eagle_ett_12", "cessna_172");
        tow.Scene.ApplyRules();

        Assert.True(tow.Monitor.IsObstacle("hangar.stl"));
        foreach (var id in (string[])["tug", "tug/towbar", "aircraft"])
            Assert.False(tow.Monitor.IsObstacle(
                tow.Scene[id].Style.Model!.OriginalString));
    }

    [Fact]
    public void SetCollider_PrismPastATugsHitch_GetsItInParts()
    {
        var tow = new Tow("lektro_ap8800sda_ez", "cessna_172");
        var tugUrl = tow.Scene["tug"].Style.Model!.OriginalString;
        var collider = new CompoundShape(
        [
            new(new([new(-3, 0), new(3, 0), new(3, 0.1), new(-3, 0.1)]), 0, 0.1)
        ]);

        Assert.Same(collider, tow.Monitor.SetCollider("crate.glb", collider));
        Assert.Equal(3, tow.Monitor.SetCollider(tugUrl, collider).Prisms.Length);
    }

    [Fact]
    public void CheckCollision_VehicleWithoutPrismsPart_DoesNotCollide()
    {
        var tow = new Tow("lektro_ap8800sda_ez", "cessna_172");
        tow.LoadColliders();
        // Prisms of no vehicle, at the towed gear.
        tow.Scene.SetBoxes(
            tow.Scene["aircraft/collider/prisms"] with { Id = "obstacle" });
        Assert.Equal(
            ["obstacle", "tug/collider/prisms", "aircraft/collider/prisms"],
            tow.Monitor.CheckCollision().Keys);

        tow.Scene.Remove("tug/collider/prisms");

        Assert.Equal(
            ["obstacle", "aircraft/collider/prisms"],
            tow.Monitor.CheckCollision().Keys);
    }

    [Fact]
    public void CheckCollision_TowbarWithoutPrismsPart_DoesNotCollide()
    {
        var tow = new Tow("eagle_ett_12", "cessna_172");
        tow.LoadColliders();
        // Prisms of no vehicle, at the towed gear.
        tow.Scene.SetBoxes(
            tow.Scene["aircraft/collider/prisms"] with { Id = "obstacle" });
        Assert.Equal(
            [
                "obstacle",
                "tug/towbar/collider/prisms",
                "aircraft/collider/prisms"
            ],
            tow.Monitor.CheckCollision().Keys);

        tow.Scene.Remove("tug/towbar/collider/prisms");

        Assert.Equal(
            ["obstacle", "aircraft/collider/prisms"],
            tow.Monitor.CheckCollision().Keys);
    }

    // Restores saved boxes to a new monitor, which knows no connections.
    private static Scene Reload(
        BoxPrimitive[] savedBoxes,
        out PlanningSceneMonitor monitor)
    {
        var scene = new Scene();
        scene.ReplaceBoxes(savedBoxes);
        monitor = new();
        scene.AddRule(monitor.Update);
        return scene;
    }

    private static void AssertEqual(Pose2d expected, Pose2d actual)
    {
        Assert.Equal(expected.X, actual.X, 1e-4);
        Assert.Equal(expected.Y, actual.Y, 1e-4);
        Assert.Equal(expected.Theta, actual.Theta, 1e-4);
    }

    // A scene of a tug that holds an aircraft's towed gear at these articulation
    // angles.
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
            {
                var towbarBox = new Obb2d(
                    _tug.Info.GetTowbarPose(tugPose, towbarAngle)
                        .TransformPose(new(-towbarLength / 2, 0, 0)),
                    towbarLength / 2,
                    0.075);
                Scene.SetBox("tug/towbar", towbarBox);
                Scene.SetBox(
                    "tug/towbar/collider/prisms",
                    towbarBox,
                    Scene.DefaultStyle with
                    {
                        Model = new(
                            _tug.Towbar!.VisualMeshFilename, UriKind.Relative),
                        ModelBoundsCenter = new(-towbarLength / 2, 0),
                        Display = ModelDisplayMode.Prisms
                    });
            }
            var tugBox = Place(_tug, "tug", tugPose, TugBoundsCenter);
            var aircraftBox = Place(
                _aircraft,
                "aircraft",
                Vehicle.GetAircraftPose(new(tugPose, towingAngle, towbarAngle)),
                AircraftBoundsCenter);
            Scene.SetBoxes(
                tugBox,
                tugBox with
                {
                    Id = "tug/collider/prisms",
                    Style = tugBox.Style with { Display = ModelDisplayMode.Prisms }
                },
                aircraftBox,
                aircraftBox with
                {
                    Id = "aircraft/collider/prisms",
                    Style = aircraftBox.Style with
                    {
                        Display = ModelDisplayMode.Prisms
                    }
                });
            Scene.AddRule(Monitor.Update);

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
                        typeof(PlanningSceneMonitor).Assembly
                            .GetManifestResourceStream(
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
                        Model = new Uri(description.VisualMeshFilename),
                        ModelBoundsCenter = boundsCenter
                    });
            }
        }

        public Scene Scene { get; } = new();

        public PlanningSceneMonitor Monitor { get; } = new();

        public ArticulatedVehicle Vehicle => new(_tug.Info, _aircraft.Info);

        public Pose2d TugPose
            => _tug.GetVehiclePose(Scene["tug"].GetModelPose());

        public Pose2d AircraftPose
            => _aircraft.GetVehiclePose(
                Scene["aircraft"].GetModelPose());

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

        public void MoveTug(Point2d offset)
            => Scene.SetBoxes(
            [
                .. Scene.Boxes
                    .Where(box => box.Id.StartsWith("tug"))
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

        // Another tug like it, this far from it, first in the scene.
        public void AddOtherTug(Point2d offset)
            => Scene.ReplaceBoxes(
            [
                .. Scene.Boxes
                    .Where(box => box.Id.StartsWith("tug"))
                    .Select(box => box with
                    {
                        Id = $"other_{box.Id}",
                        Box = new(
                            box.Box.Pose with
                            {
                                X = box.Box.Pose.X + offset.X,
                                Y = box.Box.Pose.Y + offset.Y
                            },
                            box.Box.HalfLength,
                            box.Box.HalfWidth)
                    }),
                .. Scene.Boxes
            ]);

        // Colliders, in their models' frames, of a cube at the tug's hitch, at its
        // towbar's head, and of the towed gear, with a cube of the fuselage far
        // over the tug's.
        public void LoadColliders()
        {
            SetCollider(
                _tug.VisualMeshFilename,
                _tug.VisualMeshOrigin.InverseTransformPoint(
                    _tug.Info.GetHitch(default)),
                0);
            if (_tug.Towbar is { } towbar)
                SetCollider(
                    towbar.VisualMeshFilename,
                    new(-_tug.Info.TowbarLength!.Value, 0),
                    0);
            SetCollider(
                _aircraft.VisualMeshFilename,
                _aircraft.VisualMeshOrigin.InverseTransformPoint(
                    _aircraft.Info.GetCouplingPoint(default)),
                0,
                5);

            void SetCollider(string url, Point2d center, params double[] minHeights)
            {
                const double HalfSize = 0.1;
                var (x, y) = center;
                Monitor.SetCollider(
                    url,
                    new(
                    [
                        .. minHeights.Select(minZ => new ConvexPrism3d(
                            new(
                            [
                                new(x - HalfSize, y - HalfSize),
                                new(x + HalfSize, y - HalfSize),
                                new(x + HalfSize, y + HalfSize),
                                new(x - HalfSize, y + HalfSize)
                            ]),
                            minZ,
                            minZ + 2 * HalfSize))
                    ]));
                Scene.ApplyRules();
            }
        }

        // Pulls the handle, turned to an angle, or as near as its range allows.
        public void Drive(string id, double angle, double travel)
        {
            var handle = Monitor.GetDriveHandle(id)!.Value;
            Monitor.Drive(
                Scene,
                id,
                Math.Clamp(angle, handle.MinAngle, handle.MaxAngle),
                travel);
        }
    }
}
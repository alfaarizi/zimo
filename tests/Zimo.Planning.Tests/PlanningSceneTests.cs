using Zimo.Core.Geometry;
using Zimo.Core.Numerics;
using Zimo.Planning.CollisionDetection;
using Zimo.Planning.Vehicles;

namespace Zimo.Planning.Tests;

public class PlanningSceneTests
{
    private static readonly CompoundShape Cube = new([CreateCube(0)]);

    // Its towed gear is the second of its cubes, 10 m ahead of its base link,
    // and its model faces backward.
    private static readonly VehicleDescription<AircraftInfo> AircraftDescription
        = new VehicleDescription<AircraftInfo>(
            new(10, 1),
            "aircraft.glb",
            new(0, 0, Math.PI),
            TowedGear: new(new(new(10, 0), 1), 0, 1))
        {
            CollisionShape = new([CreateCube(0), CreateCube(-10)])
        };

    // Its hitch is at its base link, at one end of its only prism, 5.5 m long.
    private static readonly VehicleDescription<TugInfo> TugDescription
        = new VehicleDescription<TugInfo>(
            new(MotionModel.DifferentialDrive, 0),
            "tug.glb",
            new(1, 0, 0),
            Hitch: new(new(default, 1), 0, 1))
        {
            CollisionShape = new([CreatePrism(-1.5, 4)])
        };

    // Its bar is 10 m long, in three parts, of which only the middle one may not
    // touch what it couples.
    private static readonly VehicleDescription<TugInfo> TowbarTugDescription
        = TugDescription with
        {
            Info = new(
                MotionModel.DifferentialDrive,
                0,
                towbarLength: 10,
                maxTowbarAngle: Math.PI / 2),
            Towbar = new(
                "towbar.glb",
                new(new(default, 1), 0, 1),
                new(new(new(-10, 0), 1), 0, 1))
            {
                CollisionShape = new(
                [
                    CreateCube(0),
                    CreatePrism(-9, -1),
                    CreateCube(-10)
                ])
            }
        };

    [Fact]
    public void Update_WithoutAnObject_RemovesIt()
    {
        var scene = new PlanningScene();
        scene.Update([new("a", Cube, default), new("b", Cube, default)], [], []);
        Assert.NotEmpty(scene.CheckCollision().CollidingPrismIndicesById);

        scene.Update([new("b", Cube, default)], [], []);

        Assert.Equal(["b"], scene.CollisionObjectsById.Keys);
        Assert.Empty(scene.CheckCollision().CollidingPrismIndicesById);
    }

    [Theory]
    [InlineData(10, "aircraft", false)]
    [InlineData(10, "other", true)]
    [InlineData(10, null, false)]
    [InlineData(0, "aircraft", true)]
    [InlineData(0, null, true)]
    [InlineData(10.8, null, false)]
    [InlineData(9.2, "aircraft", true)]
    [InlineData(9.2, null, true)]
    [InlineData(6, "aircraft", true)]
    [InlineData(6, null, true)]
    public void CheckCollision_TugOnAnAircraft_MayTouchOnlyItsTowedGearAtItsHitch(
        double tugX,
        string? towedAircraftId,
        bool isCollision)
    {
        var scene = new PlanningScene();

        // All are new at first, then the tug alone moves, so each leads the pair.
        foreach (var offset in (double[])[0, 0.1])
        {
            scene.Update(
                [],
                [new("tug", TugDescription, new(tugX + offset, 0, 0))
                {
                    TowedAircraftId = towedAircraftId
                }],
                [
                    new("other", AircraftDescription, new(0, 50, 0)),
                    new("aircraft", AircraftDescription, default)
                ]);

            Assert.Equal(
                isCollision,
                scene.CheckCollision().CollidingPrismIndicesById.Count > 0);
        }
    }

    [Fact]
    public void CheckCollision_ConnectedTug_StillCollidesWithEverythingElse()
    {
        var scene = new PlanningScene();

        // The other aircraft's towed gear and the other tug lie there too.
        scene.Update(
            [new("obstacle", Cube, new(10, 0, 0))],
            [
                new("tug", TugDescription, new(10, 0, 0), 0, "aircraft"),
                new("otherTug", TugDescription, new(10, 0, 0))
            ],
            [
                new("aircraft", AircraftDescription, default),
                new("other", AircraftDescription, new(20, 0, Math.PI))
            ]);

        var indicesById = scene.CheckCollision().CollidingPrismIndicesById;
        Assert.Equal(
            ["obstacle", "tug", "otherTug", "aircraft", "other"],
            indicesById.Keys);
        Assert.Equal([1], indicesById["other"]);
    }

    // Part of its only prism lies in the towed gear's cylinder, and only the
    // hitch touches it.
    [Fact]
    public void CheckCollision_AircraftPrismPastTheTowedGear_CollidesWithTheHitch()
    {
        var scene = new PlanningScene();

        scene.Update(
            [],
            [new("tug", TugDescription, new(10, 0, 0), 0, "aircraft")],
            [
                new(
                    "aircraft",
                    AircraftDescription with
                    {
                        CollisionShape = new([CreatePrism(-10.5, -5)])
                    },
                    default)
            ]);

        Assert.NotEmpty(scene.CheckCollision().CollidingPrismIndicesById);
    }

    [Fact]
    public void CheckCollision_TugWithoutAHitch_CollidesWithTheTowedGear()
    {
        var scene = new PlanningScene();

        scene.Update(
            [],
            [
                new(
                    "tug",
                    TugDescription with { Hitch = null, CollisionShape = Cube },
                    new(9.9, 0, 0))
            ],
            [new("aircraft", AircraftDescription, default)]);

        Assert.Equal(
            [1], scene.CheckCollision().CollidingPrismIndicesById["aircraft"]);
    }

    [Fact]
    public void CheckCollision_AnotherTugTowsTheAircraft_CollidesWithItsTowedGear()
    {
        var scene = new PlanningScene();
        var tug = new Tug("tug", TugDescription, new(10, 0, 0));
        var otherTug = new Tug("otherTug", TugDescription, new(0, 50, 0));
        Aircraft[] aircraft = [new("aircraft", AircraftDescription, default)];
        scene.Update([], [tug, otherTug], aircraft);
        Assert.Empty(scene.CheckCollision().CollidingPrismIndicesById);

        scene.Update(
            [], [tug, otherTug with { TowedAircraftId = "aircraft" }], aircraft);

        Assert.Equal(
            ["tug", "aircraft"],
            scene.CheckCollision().CollidingPrismIndicesById.Keys);
    }

    // The towed gear is at 10 m, and so are the bar's head at a tug at 20 m, its
    // middle at one at 15 m, and the tug's own hitch at one at 10 m.
    [Theory]
    [InlineData(20, 0, "aircraft", new string[0])]
    [InlineData(20, 0, null, new string[0])]
    [InlineData(20, 0, "other", new[] { "tug/towbar", "aircraft" })]
    [InlineData(15, 0, "aircraft", new[] { "tug/towbar", "aircraft" })]
    [InlineData(15, 0, null, new[] { "tug/towbar", "aircraft" })]
    [InlineData(10, Math.PI / 2, "aircraft", new[] { "tug", "aircraft" })]
    public void CheckCollision_TugWithATowbar_MayTouchOnlyTheTowedGearAtItsHead(
        double tugX,
        double towbarAngle,
        string? towedAircraftId,
        string[] collidingIds)
    {
        var scene = new PlanningScene();

        // All are new at first, then one alone moves, so each leads the pair.
        foreach (var (tugOffset, aircraftOffset) in
            ((double, double)[])[(0, 0), (0.1, 0), (0.1, 0.1)])
        {
            scene.Update(
                [],
                [
                    new(
                        "tug",
                        TowbarTugDescription,
                        new(tugX + tugOffset, 0, 0),
                        towbarAngle,
                        towedAircraftId)
                ],
                [
                    new("aircraft", AircraftDescription, new(aircraftOffset, 0, 0)),
                    new("other", AircraftDescription, new(0, 50, 0))
                ]);

            Assert.Equal(
                collidingIds,
                scene.CheckCollision().CollidingPrismIndicesById.Keys);
        }
    }

    [Fact]
    public void CheckCollision_TowbarWithoutAShape_DoesNotCollide()
    {
        var scene = new PlanningScene();
        var tug = new Tug("tug", TowbarTugDescription, new(15, 0, 0));
        var towbar = TowbarTugDescription.Towbar!;
        Aircraft[] aircraft = [new("aircraft", AircraftDescription, default)];
        scene.Update([], [tug], aircraft);
        Assert.NotEmpty(scene.CheckCollision().CollidingPrismIndicesById);

        scene.Update(
            [],
            [
                tug with
                {
                    Description = TowbarTugDescription with
                    {
                        Towbar = towbar with { CollisionShape = null }
                    }
                }
            ],
            aircraft);

        Assert.Empty(scene.CheckCollision().CollidingPrismIndicesById);
    }

    [Fact]
    public void CheckCollision_UntowedAircraft_CollidesAtItsTowedGearWithNonTugs()
    {
        var scene = new PlanningScene();
        var aircraft = new Aircraft("aircraft", AircraftDescription, default);

        scene.Update([new("obstacle", Cube, new(10, 0, 0))], [], [aircraft]);
        Assert.Equal(
            [1], scene.CheckCollision().CollidingPrismIndicesById["aircraft"]);

        scene.Update([], [], [aircraft, aircraft with { Id = "other" }]);
        Assert.Equal(
            [0, 1], scene.CheckCollision().CollidingPrismIndicesById["aircraft"]);
    }

    [Fact]
    public void CheckCollision_VehicleWithoutAShape_DoesNotCollide()
    {
        var scene = new PlanningScene();

        scene.Update(
            [new("obstacle", Cube, default)],
            [new("tug", TugDescription with { CollisionShape = null }, default)],
            []);

        Assert.Empty(scene.CheckCollision().CollidingPrismIndicesById);
    }

    private static ConvexPrism3d CreateCube(double x)
        => CreatePrism(x - 0.5, x + 0.5);

    private static ConvexPrism3d CreatePrism(double minX, double maxX)
        => new(
            new(
            [
                new(minX, -0.5),
                new(maxX, -0.5),
                new(maxX, 0.5),
                new(minX, 0.5)
            ]),
            0,
            1);
}
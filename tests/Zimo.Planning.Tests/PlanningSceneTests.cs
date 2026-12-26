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
            new(new(new(10, 0), 1), 0, 1))
        {
            CollisionShape = new([CreateCube(0), CreateCube(-10)])
        };

    private static readonly VehicleDescription<TugInfo> TugDescription
        = new VehicleDescription<TugInfo>(
            new(MotionModel.DifferentialDrive, 0), "tug.glb", default)
        {
            CollisionShape = Cube
        };

    [Fact]
    public void Update_WithoutAnObject_RemovesIt()
    {
        var scene = new PlanningScene();
        scene.Update([new("a", Cube, default), new("b", Cube, default)], [], []);
        Assert.True(scene.CheckCollision().IsCollision);

        scene.Update([new("b", Cube, default)], [], []);

        Assert.Equal(["b"], scene.CollisionObjectsById.Keys);
        Assert.False(scene.CheckCollision().IsCollision);
    }

    [Theory]
    [InlineData(10, "aircraft", false)]
    [InlineData(10, "other", true)]
    [InlineData(10, null, false)]
    [InlineData(0, "aircraft", true)]
    [InlineData(0, null, true)]
    public void CheckCollision_TugOnAnAircraft_MayTouchOnlyItsTowedGear(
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

            Assert.Equal(isCollision, scene.CheckCollision().IsCollision);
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

    [Fact]
    public void CheckCollision_AnotherTugTowsTheAircraft_CollidesWithItsTowedGear()
    {
        var scene = new PlanningScene();
        var tug = new Tug("tug", TugDescription, new(10, 0, 0));
        var otherTug = new Tug("otherTug", TugDescription, new(0, 50, 0));
        Aircraft[] aircraft = [new("aircraft", AircraftDescription, default)];
        scene.Update([], [tug, otherTug], aircraft);
        Assert.False(scene.CheckCollision().IsCollision);

        scene.Update(
            [], [tug, otherTug with { TowedAircraftId = "aircraft" }], aircraft);

        Assert.Equal(
            ["tug", "aircraft"],
            scene.CheckCollision().CollidingPrismIndicesById.Keys);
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

        Assert.False(scene.CheckCollision().IsCollision);
    }

    private static ConvexPrism3d CreateCube(double x)
        => new(
            new(
            [
                new(x - 0.5, -0.5),
                new(x + 0.5, -0.5),
                new(x + 0.5, 0.5),
                new(x - 0.5, 0.5)
            ]),
            0,
            1);
}
using Zimo.Core.Geometry;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning.Tests;

public class PlanningSceneTests
{
    [Fact]
    public void Update_WithoutAnObject_RemovesIt()
    {
        var shape = new CompoundShape(
        [
            new(new ConvexPolygon2d([new(0, 0), new(1, 0), new(0, 1)]), 0, 1)
        ]);
        var scene = new PlanningScene();
        scene.Update([new("a", shape, default), new("b", shape, default)]);
        Assert.True(scene.CheckCollision().IsCollision);

        scene.Update([new("b", shape, default)]);

        Assert.Equal(["b"], scene.CollisionObjectsById.Keys);
        Assert.False(scene.CheckCollision().IsCollision);
    }
}
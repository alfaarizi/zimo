using System.Runtime.InteropServices;
using Zimo.Core.Geometry;
using Zimo.Planning.CollisionDetection;

namespace Zimo.Planning.Tests.CollisionDetection;

public class CollisionEnvironmentTests
{
    // Two unit cubes on the floor, side by side along +X, 1 m apart, and a
    // third over the first.
    private static readonly CompoundShape Shape = new(
    [
        CreateCube(0, 0),
        CreateCube(2, 0),
        CreateCube(0, 5)
    ]);

    [Theory]
    [InlineData(1, true)]
    [InlineData(1.001, false)]
    public void CheckCollision_AtFaces_CollidesOnceTouching(
        double distance,
        bool isCollision)
    {
        var cube = new CompoundShape([CreateCube(0, 0)]);

        var result = new CollisionEnvironment().CheckCollision(
        [
            new("a", cube, default),
            new("b", cube, new(0, distance, 0))
        ]);

        Assert.Equal(
            isCollision,
            result.CollidingPrismIndicesById.Count > 0);
    }

    [Fact]
    public void CheckCollision_Overlap_ReportsItsPrismsInOrder()
    {
        // The second cube of c lies in the first of a, and its first in the
        // second of b.
        var result = new CollisionEnvironment().CheckCollision(
        [
            new("c", Shape, new(-2, 0, 0)),
            new("b", Shape, new(-4, 0, 0)),
            new("a", Shape, default),
            new("far", Shape, new(50, 0, 0))
        ]);

        Assert.Equal(["c", "b", "a"], result.CollidingPrismIndicesById.Keys);
        Assert.Equal([0, 1], result.CollidingPrismIndicesById["c"]);
        Assert.Equal([1], result.CollidingPrismIndicesById["b"]);
        Assert.Equal([0], result.CollidingPrismIndicesById["a"]);
    }

    [Fact]
    public void CheckCollision_AtTheLastOfManyPrisms_ReportsOnlyIt()
    {
        const int LastPrismIndex = 39;
        var row = new CompoundShape(
        [
            .. Enumerable.Range(0, LastPrismIndex + 1)
                .Select(prismIndex => CreateCube(2 * prismIndex, 0))
        ]);

        var result = new CollisionEnvironment().CheckCollision(
        [
            new("row", row, default),
            new("cube", new([CreateCube(2 * LastPrismIndex, 0)]), default)
        ]);

        Assert.Equal([LastPrismIndex], result.CollidingPrismIndicesById["row"]);
    }

    // An unchanged result is not drawn again.
    [Fact]
    public void CheckCollision_MovesWithoutTouching_ReturnsTheLastResult()
    {
        var environment = new CollisionEnvironment();

        var result = CheckWithObjectAt(10);
        var sameResult = CheckWithObjectAt(11);
        var changedResult = CheckWithObjectAt(1);

        Assert.NotEmpty(result.CollidingPrismIndicesById);
        Assert.Same(result, sameResult);
        Assert.Contains("moving", changedResult.CollidingPrismIndicesById.Keys);

        CollisionResult CheckWithObjectAt(double y)
            => environment.CheckCollision(
            [
                new("a", Shape, default),
                new("b", Shape, new(0.5, 0, 0)),
                new("moving", Shape, new(0, y, 0))
            ]);
    }

    [Fact]
    public void CheckCollision_AfterChanges_MatchesANewEnvironment()
    {
        const int CheckCount = 500;
        const int MaxObjectCount = 6;
        // In meters, small enough that some collide and some don't.
        const double SceneSize = 12;
        var random = new Random(5);
        var environment = new CollisionEnvironment();
        List<CollisionObject> collisionObjects = [];

        for (var checkIndex = 0; checkIndex < CheckCount; checkIndex++)
        {
            // Moves, adds or removes one, then sometimes reorders them all.
            var id = random.Next(MaxObjectCount).ToString();
            collisionObjects.RemoveAll(collisionObject => collisionObject.Id == id);
            if (random.Next(4) > 0)
                collisionObjects.Add(new(id, Shape, new(
                    SceneSize * random.NextDouble(),
                    SceneSize * random.NextDouble(),
                    Math.Tau * random.NextDouble())));
            if (random.Next(10) == 0)
                random.Shuffle(CollectionsMarshal.AsSpan(collisionObjects));

            var result = environment.CheckCollision([.. collisionObjects]);

            Assert.Equal(
                new CollisionEnvironment()
                    .CheckCollision([.. collisionObjects])
                    .CollidingPrismIndicesById,
                result.CollidingPrismIndicesById);
        }
    }

    private static ConvexPrism3d CreateCube(double x, double minZ)
        => new(
            new(
            [
                new(x - 0.5, -0.5),
                new(x + 0.5, -0.5),
                new(x + 0.5, 0.5),
                new(x - 0.5, 0.5)
            ]),
            minZ,
            minZ + 1);
}
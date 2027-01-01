using Zimo.UI.Editing;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Tests;

public class SceneTests
{
    [Fact]
    public void Boxes_AfterEachChange_LeaveEarlierSnapshotsAsTheyWere()
    {
        var scene = new Scene();
        var box = new Obb2d(default, 1, 1);
        scene.SetBox("a", box);
        scene.SetBox("b", box);
        var boxes = scene.Boxes;

        scene.SetBox("a", new Obb2d(new(1, 0, 0), 1, 1));
        scene.Remove("b");

        Assert.Equal([1], scene.Boxes.Select(changed => changed.Box.Pose.X));
        Assert.Equal([0, 0], boxes.Select(earlier => earlier.Box.Pose.X));
        scene.ReplaceBoxes(boxes.AsSpan());
        Assert.Equal<BoxPrimitive>(boxes, scene.Boxes);
        scene.Clear();
        Assert.Empty(scene.Boxes);
    }

    [Fact]
    public void SetBoxes_MovingOne_KeepsTheOthersInstances()
    {
        var scene = new Scene();
        scene.SetBox("a", new Obb2d(default, 1, 1));
        scene.SetBox("b", new Obb2d(default, 1, 1));
        var boxes = scene.Boxes;

        scene.SetBox("b", new Obb2d(new(1, 0, 0), 1, 1));

        Assert.Same(boxes[0], scene.Boxes[0]);
        Assert.NotSame(boxes[1], scene.Boxes[1]);
    }

    [Fact]
    public void AddColliders_ObjectWithModelsUnderIt_AddsThemToEach()
    {
        var scene = new Scene();
        var box = new Obb2d(default, 1, 1);
        var style = Scene.DefaultStyle with
        {
            Model = new("model.glb", UriKind.Relative)
        };
        scene.SetBox("tug", box, style);
        scene.SetBox("tug/towbar", box, style);
        scene.SetBox("tug2", box, style);
        HashSet<string> ids = ["tug"];
        Assert.True(scene.CanAddCollider(ids));

        scene.AddColliders(ids);

        Assert.False(scene.CanAddCollider(ids));
        Assert.Equal(
            [
                "tug/collider/prisms",
                "tug/collider/bounding_boxes",
                "tug/towbar/collider/prisms",
                "tug/towbar/collider/bounding_boxes"
            ],
            scene.Boxes
                .Select(added => added.Id)
                .Where(id => id.Contains("/collider/")));
    }
}
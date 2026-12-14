using System.Runtime.InteropServices;
using Zimo.Core.Geometry;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Editing;

internal static class SceneExtensions
{
    // Green, the usual collider color in Unreal and Isaac Sim.
    private const uint ColliderColor = 0x5cc98a;

    private const string PrismsPath = "collider/prisms";

    // A collider groups the prisms that collide and the circles that collision
    // checks test first.
    private static readonly (string Path, ModelDisplay Display)[] ColliderParts =
    [
        (PrismsPath, ModelDisplay.Prisms),
        ("collider/bounding_circles", ModelDisplay.BoundingCircles),
        ("collider/covering_circles", ModelDisplay.CoveringCircles),
        ("collider/inscribed_circles", ModelDisplay.InscribedCircles)
    ];

    /// <summary>
    /// Determines whether any object of <paramref name="ids"/> can take a
    /// collider.
    /// </summary>
    public static bool CanAddCollider(this Scene scene, IEnumerable<string> ids)
        => ids.Any(id => CanAddCollider(scene, scene[id]));

    /// <summary>
    /// Adds a collider to each object of <paramref name="ids"/> drawn as a mesh
    /// and without one, and returns the ids of the colliders' prisms.
    /// </summary>
    /// <remarks>
    /// Each part of a collider is a child of its object, so the collider moves,
    /// hides, copies and deletes with it.
    /// </remarks>
    public static string[] AddColliders(this Scene scene, IEnumerable<string> ids)
    {
        BoxPrimitive[] boxes =
        [
            .. ids.Select(id => scene[id]).Where(box => CanAddCollider(scene, box))
        ];
        scene.SetBoxes(
        [
            .. boxes.SelectMany(box => ColliderParts.Select(part => box with
            {
                Id = $"{box.Id}/{part.Path}",
                Style = box.Style with
                {
                    Color = ColliderColor,
                    FillMode = FillMode.Wireframe,
                    Display = part.Display
                }
            }))
        ]);
        return [.. boxes.Select(box => $"{box.Id}/{PrismsPath}")];
    }

    /// <summary>
    /// Replaces each object of <paramref name="ids"/> with
    /// <paramref name="edit"/> of it, and changes each descendant as its
    /// nearest edited ancestor changed. Throws an
    /// <see cref="ArgumentException"/>, changing nothing, if any would be
    /// invalid.
    /// </summary>
    public static void Edit(
        this Scene scene,
        IEnumerable<string> ids,
        Func<BoxPrimitive, BoxPrimitive> edit)
    {
        var edits = ids
            .Select(id => scene[id])
            .ToDictionary(box => box.Id, box => (Before: box, After: edit(box)));

        List<BoxPrimitive> boxes = [];
        foreach (var box in scene.Boxes)
        {
            for (var id = box.Id; id is not null; id = ScenePath.GetParent(id))
            {
                if (!edits.TryGetValue(id, out var change))
                    continue;

                boxes.Add(id == box.Id
                    ? change.After
                    : (BoxPrimitive)Field.Primitive.Shift(
                        box, change.Before, change.After));
                break;
            }
        }

        scene.SetBoxes(CollectionsMarshal.AsSpan(boxes));
    }

    /// <summary>
    /// Adds a box under <paramref name="id"/>, or the first free id like it,
    /// and returns that id.
    /// </summary>
    public static string Add(
        this Scene scene,
        string id,
        Obb2d box,
        VisualStyle? style = null)
    {
        id = ReserveUniqueId(GetUsedIds(scene), id);
        scene.SetBox(id, box, style);
        return id;
    }

    /// <summary>
    /// Copies each object of <paramref name="ids"/>, with its descendants,
    /// under the first free id like its own, and returns the copies' ids.
    /// </summary>
    public static string[] Duplicate(this Scene scene, IReadOnlySet<string> ids)
    {
        var usedIds = GetUsedIds(scene);
        OrderedDictionary<string, string> copies = new();
        List<BoxPrimitive> boxes = [];
        foreach (var box in scene.Boxes)
        {
            // The topmost of ids at or above the box.
            var root = ScenePath.GetAncestorsAndSelf(box.Id)
                .LastOrDefault(ids.Contains);
            if (root is null)
                continue;

            if (!copies.TryGetValue(root, out var copy))
                copies.Add(root, copy = ReserveUniqueId(usedIds, root));
            boxes.Add(box with { Id = copy + box.Id[root.Length..] });
        }

        scene.SetBoxes(CollectionsMarshal.AsSpan(boxes));
        return [.. copies.Values];
    }

    /// <summary>
    /// Removes each object of <paramref name="ids"/> and its descendants.
    /// </summary>
    public static void Delete(this Scene scene, IReadOnlySet<string> ids)
        => scene.ReplaceBoxes([.. scene.Boxes.Where(
            box => !ScenePath.GetAncestorsAndSelf(box.Id).Any(ids.Contains))]);

    private static bool CanAddCollider(Scene scene, BoxPrimitive box)
        => box.Style is { Model: not null, Display: ModelDisplay.Mesh }
            && !scene.Contains($"{box.Id}/{PrismsPath}");

    // The ids at or above an object's.
    private static HashSet<string> GetUsedIds(Scene scene)
        => [.. scene.Boxes.SelectMany(
            box => ScenePath.GetAncestorsAndSelf(box.Id))];

    // Marks used, and returns, id or else the first free id numbered like it:
    // box2 for box or box1.
    private static string ReserveUniqueId(HashSet<string> usedIds, string id)
    {
        var stem = id.TrimEnd("0123456789");
        for (var n = 2; !usedIds.Add(id); n++)
            id = $"{stem}{n}";
        return id;
    }
}
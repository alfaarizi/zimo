using System.Runtime.InteropServices;
using Zimo.Core.Geometry;
using Zimo.Visualization;
using Zimo.Visualization.Primitives;

namespace Zimo.UI.Editing;

internal static class SceneExtensions
{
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
namespace Zimo.UI;

/// <summary>
/// Object ids as '/'-separated paths: "vehicle/bounds" is a child of
/// "vehicle", and top-level paths are children of the root path, "".
/// </summary>
internal static class ScenePath
{
    public const string Root = "";

    public static string? GetParent(string path)
    {
        if (path == Root)
            return null;

        var separator = IndexOfSeparator(path);
        return separator < 0 ? Root : path[..separator];
    }

    public static string GetName(string path)
        => path[(IndexOfSeparator(path) + 1)..];

    /// <summary>The path, its parent, and so on to the root path.</summary>
    public static IEnumerable<string> GetAncestorsAndSelf(string path)
    {
        for (string? current = path;
             current is not null;
             current = GetParent(current))
            yield return current;
    }

    public static bool IsDescendant(string path, string ancestor)
    {
        var parent = GetParent(path);
        while (parent is not null)
        {
            if (parent == ancestor)
                return true;
            parent = GetParent(parent);
        }
        return false;
    }

    // A '/' separates only between non-empty segments, so no name is empty.
    private static int IndexOfSeparator(string path)
    {
        var index = path.LastIndexOf('/');
        return index > 0 && index < path.Length - 1 ? index : -1;
    }
}
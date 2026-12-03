namespace Zimo.UI.Components;

internal sealed class SceneHierarchy
{
    private readonly Dictionary<string, SceneNode> _nodes
        = new(StringComparer.Ordinal);

    private readonly HashSet<string> _expandedPaths
        = new(StringComparer.Ordinal) { "" };

    public SceneNode Root { get; }
        = new("", "root", null);

    /// <summary>
    /// Incremented when the tree is rebuilt or a node expands or collapses.
    /// </summary>
    public long Version { get; private set; }

    public void Rebuild(IEnumerable<string> ids)
    {
        _nodes.Clear();
        Root.Children.Clear();
        foreach (var id in ids)
            GetOrAdd(id);
        Version++;
    }

    public bool IsExpanded(SceneNode node)
        => node.Children.Count > 0 && _expandedPaths.Contains(node.Path);

    public void SetExpanded(SceneNode node, bool expanded)
    {
        if (node.Children.Count == 0)
            return;
        var changed = expanded
                        ? _expandedPaths.Add(node.Path)
                        : _expandedPaths.Remove(node.Path);
        if (changed)
            Version++;
    }

    public void ExpandAncestors(string path)
    {
        if (!_nodes.TryGetValue(path, out var node))
            return;
        for (var parent = node.Parent; parent is not null; parent = parent.Parent)
            SetExpanded(parent, true);
    }

    private SceneNode GetOrAdd(string path)
    {
        if (_nodes.TryGetValue(path, out var node))
            return node;

        var separator = path.LastIndexOf('/');
        var parent = separator > 0 && separator < path.Length - 1
                        ? GetOrAdd(path[..separator])
                        : Root;
        var name = parent == Root
                        ? path
                        : path[(separator + 1)..];

        node = new(path, name, parent);

        _nodes.Add(path, node);
        parent.Children.Add(node);

        return node;
    }
}
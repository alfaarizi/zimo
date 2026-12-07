namespace Zimo.UI.Components;

internal sealed class SceneHierarchy
{
    private readonly Dictionary<string, SceneNode> _nodes
        = new(StringComparer.Ordinal);

    private readonly HashSet<string> _expandedPaths
        = new(StringComparer.Ordinal) { ScenePath.Root };

    public SceneNode Root { get; }
        = new(ScenePath.Root, "root", null);

    /// <summary>
    /// Incremented when the tree is rebuilt or a node expands or collapses.
    /// </summary>
    public long Version { get; private set; }

    public void Rebuild(IEnumerable<string> ids)
    {
        _nodes.Clear();
        _nodes.Add(Root.Path, Root);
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

        // Only the root has no parent, and it is always present.
        var parent = GetOrAdd(ScenePath.GetParent(path)!);
        node = new(path, ScenePath.GetName(path), parent);

        _nodes.Add(path, node);
        parent.Children.Add(node);

        return node;
    }
}
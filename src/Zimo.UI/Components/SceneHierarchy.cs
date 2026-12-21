namespace Zimo.UI.Components;

/// <summary>
/// The scene's objects as a tree, expanded at the paths given, or else at
/// the root.
/// </summary>
internal sealed class SceneHierarchy(IEnumerable<string>? expandedPaths)
{
    private readonly Dictionary<string, SceneNode> _nodesByPath
        = new(StringComparer.Ordinal);

    private readonly HashSet<string> _expandedPaths
        = new(expandedPaths ?? [ScenePath.Root], StringComparer.Ordinal);

    public SceneNode Root { get; }
        = new(ScenePath.Root, "root", null);

    /// <summary>The paths expanded, of the nodes in the tree.</summary>
    public IEnumerable<string> ExpandedPaths
        => _expandedPaths.Where(_nodesByPath.ContainsKey);

    /// <summary>
    /// Incremented when the tree is rebuilt or a node expands or collapses.
    /// </summary>
    public long Version { get; private set; }

    public void Rebuild(IEnumerable<string> ids)
    {
        _nodesByPath.Clear();
        _nodesByPath.Add(Root.Path, Root);
        Root.Children.Clear();
        foreach (var id in ids)
            GetOrAddNode(id);
        Version++;

        SceneNode GetOrAddNode(string path)
        {
            if (_nodesByPath.TryGetValue(path, out var node))
                return node;

            // Only the root has no parent, and it is always present.
            var parent = GetOrAddNode(ScenePath.GetParent(path)!);
            node = new(path, ScenePath.GetName(path), parent);

            _nodesByPath.Add(path, node);
            parent.Children.Add(node);

            return node;
        }
    }

    public bool IsExpanded(SceneNode node)
        => node.Children.Count > 0 && _expandedPaths.Contains(node.Path);

    public void SetExpanded(SceneNode node, bool isExpanded)
    {
        if (node.Children.Count == 0)
            return;
        var isChanged = isExpanded
                        ? _expandedPaths.Add(node.Path)
                        : _expandedPaths.Remove(node.Path);
        if (isChanged)
            Version++;
    }

    public void ExpandAncestors(string path)
    {
        if (!_nodesByPath.TryGetValue(path, out var node))
            return;
        for (var parent = node.Parent; parent is not null; parent = parent.Parent)
            SetExpanded(parent, true);
    }
}
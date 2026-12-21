namespace Zimo.UI.Visibility;

/// <summary>
/// Visibility by scene path, where setting a path's visibility sets its
/// descendants' too. Paths keep theirs when their objects are removed.
/// </summary>
public sealed class VisibilityModel
{
    // Visibility that differs from the parent's, inherited by descendants.
    private readonly Dictionary<string, bool> _overrides
        = new(StringComparer.Ordinal);

    /// <summary>
    /// The paths whose visibility differs from their parents', and theirs.
    /// </summary>
    public IReadOnlyDictionary<string, bool> Overrides
        => _overrides;

    /// <summary>
    /// Incremented when a path is hidden or shown.
    /// </summary>
    public long Version { get; private set; }

    public bool IsVisible(string path)
    {
        if (_overrides.Count == 0)
            return true;

        string? currentPath = path;
        while (currentPath is not null)
        {
            if (_overrides.TryGetValue(currentPath, out var isVisible))
                return isVisible;
            currentPath = ScenePath.GetParent(currentPath);
        }
        return true;
    }

    public void SetVisible(string path, bool isVisible)
    {
        var descendants = _overrides.Keys
                          .Where(key => ScenePath.IsDescendant(key, path))
                          .ToList();
        foreach (var descendant in descendants)
            _overrides.Remove(descendant);

        var parent = ScenePath.GetParent(path);
        var isChanged = isVisible == (parent is null || IsVisible(parent))
                        ? _overrides.Remove(path)
                        : _overrides.TryAdd(path, isVisible);

        if (isChanged || descendants.Count > 0)
            Version++;
    }
}
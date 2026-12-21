using Zimo.Visualization;

namespace Zimo.UI.Selection;

public sealed class SelectionModel(Scene scene)
{
    private readonly HashSet<string> _selectedIds
        = new(StringComparer.Ordinal);

    private string? _activeId;

    private long _version;

    private long _membershipVersion
        = scene.MembershipVersion;

    public IReadOnlySet<string> SelectedIds
    {
        get
        {
            Reconcile();
            return _selectedIds;
        }
    }

    public string? ActiveId
    {
        get
        {
            Reconcile();
            return _activeId;
        }
    }

    /// <summary>
    /// Incremented when the selection or the active object changes.
    /// </summary>
    public long Version
    {
        get
        {
            Reconcile();
            return _version;
        }
    }

    /// <summary>
    /// Applies <paramref name="operation"/> to the <paramref name="ids"/> in the
    /// scene.
    /// </summary>
    /// <returns>Whether the selection changed.</returns>
    public bool Select(
        IEnumerable<string> ids,
        SelectionOperation operation,
        string? activeId = null)
    {
        Reconcile();

        var isChanged = false;

        if (operation == SelectionOperation.Replace)
        {
            var selectedIds = ids
                            .Where(scene.Contains)
                            .ToHashSet(StringComparer.Ordinal);
            if (!_selectedIds.SetEquals(selectedIds))
            {
                _selectedIds.Clear();
                _selectedIds.UnionWith(selectedIds);
                isChanged = true;
            }
        }
        else
        {
            foreach (var id in ids.Where(scene.Contains))
                isChanged |= operation == SelectionOperation.Add
                            ? _selectedIds.Add(id)
                            : _selectedIds.Remove(id) || _selectedIds.Add(id);
        }

        if (activeId is null || !_selectedIds.Contains(activeId))
            activeId = operation != SelectionOperation.Replace
                        && _activeId is not null
                        && _selectedIds.Contains(_activeId) ? _activeId : null;

        isChanged |= activeId != _activeId;
        _activeId = activeId;

        if (isChanged)
            _version++;

        return isChanged;
    }

    public bool SelectAll()
        => Select(scene.Boxes.Select(box => box.Id), SelectionOperation.Add);

    private void Reconcile()
    {
        if (_membershipVersion == scene.MembershipVersion)
            return;

        _membershipVersion = scene.MembershipVersion;

        if (_selectedIds.RemoveWhere(id => !scene.Contains(id)) == 0)
            return;

        if (_activeId is not null && !_selectedIds.Contains(_activeId))
            _activeId = null;

        _version++;
    }
}
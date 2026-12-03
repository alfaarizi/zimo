using Zimo.Visualization;

namespace Zimo.UI.Selection;

public sealed class SelectionModel(Scene scene)
{
    private readonly HashSet<string> _ids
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
            return _ids;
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
    /// Applies <paramref name="operation"/>
    /// to the <paramref name="ids"/> in the scene.
    /// </summary>
    /// <returns>Whether the selection changed.</returns>
    public bool Select(
        IEnumerable<string> ids,
        SelectionOperation operation,
        string? activeId = null)
    {
        Reconcile();

        var changed = false;

        if (operation == SelectionOperation.Replace)
        {
            var selection = ids
                            .Where(scene.Contains)
                            .ToHashSet(StringComparer.Ordinal);
            if (!_ids.SetEquals(selection))
            {
                _ids.Clear();
                _ids.UnionWith(selection);
                changed = true;
            }
        }
        else
        {
            foreach (var id in ids.Where(scene.Contains))
                changed |= operation == SelectionOperation.Add
                            ? _ids.Add(id)
                            : _ids.Remove(id) || _ids.Add(id);
        }

        if (activeId is null || !_ids.Contains(activeId))
            activeId = operation != SelectionOperation.Replace
                        && _activeId is not null
                        && _ids.Contains(_activeId) ? _activeId : null;

        changed |= activeId != _activeId;
        _activeId = activeId;

        if (changed)
            _version++;

        return changed;
    }

    public bool SelectAll()
        => Select(scene.Boxes.Select(box => box.Id), SelectionOperation.Add);

    private void Reconcile()
    {
        if (_membershipVersion == scene.MembershipVersion)
            return;

        _membershipVersion = scene.MembershipVersion;

        if (_ids.RemoveWhere(id => !scene.Contains(id)) == 0)
            return;

        if (_activeId is not null && !_ids.Contains(_activeId))
            _activeId = null;

        _version++;
    }
}
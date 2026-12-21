using Microsoft.AspNetCore.Components;
using Microsoft.JSInterop;
using Zimo.UI.Selection;

namespace Zimo.UI.Components;

/// <summary>
/// Represents a component whose JavaScript changes the selection through
/// <see cref="Select"/> and <see cref="SelectAll"/>, as selection.js calls
/// them.
/// </summary>
/// <remarks>Named as Blazor's LayoutComponentBase is.</remarks>
public abstract class SelectionComponentBase : ComponentBase
{
    [Parameter, EditorRequired]
    public SelectionModel Selection { get; set; } = null!;

    [Parameter]
    public EventCallback SelectionChanged { get; set; }

    [JSInvokable]
    public Task Select(
        string[] ids,
        SelectionOperation operation,
        string? activeId)
        => Commit(Selection.Select(ids, operation, activeId));

    [JSInvokable]
    public Task SelectAll()
        => Commit(Selection.SelectAll());

    private Task Commit(bool isChanged)
    {
        if (!isChanged)
            return Task.CompletedTask;
        StateHasChanged();
        return SelectionChanged.InvokeAsync();
    }
}
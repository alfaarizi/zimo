using Zimo.Visualization.Primitives;

namespace Zimo.UI.Persistence;

/// <summary>
/// What a reload restores: the scene, and how it is selected and shown.
/// </summary>
internal sealed record WorkspaceState(
    BoxPrimitive[] Boxes,
    string[] SelectedIds,
    string? ActiveId,
    IReadOnlyDictionary<string, bool> Visibility);
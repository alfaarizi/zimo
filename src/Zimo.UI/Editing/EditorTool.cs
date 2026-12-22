using System.Text.Json.Serialization;

namespace Zimo.UI.Editing;

/// <summary>
/// Specifies the viewport's tool, one at a time, as Unity's scene view tools.
/// </summary>
[JsonConverter(typeof(JsonStringEnumConverter<EditorTool>))]
public enum EditorTool
{
    /// <summary>Moves and turns the selection with the gizmo.</summary>
    Transform,

    /// <summary>Drives the active object's vehicle with its drive handle.</summary>
    Drive
}
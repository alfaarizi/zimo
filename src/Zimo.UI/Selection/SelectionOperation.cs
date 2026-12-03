using System.Text.Json.Serialization;

namespace Zimo.UI.Selection;

[JsonConverter(typeof(JsonStringEnumConverter<SelectionOperation>))]
public enum SelectionOperation
{
    Replace,
    Add,
    Toggle
}
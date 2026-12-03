using System.Text.Json.Serialization;

namespace Zimo.Visualization;

[JsonConverter(typeof(JsonStringEnumConverter<FillMode>))]
public enum FillMode
{
    Wireframe = 0,
    Solid = 1
}
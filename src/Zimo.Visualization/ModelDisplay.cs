using System.Text.Json.Serialization;

namespace Zimo.Visualization;

/// <summary>Specifies what a box draws of its model.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ModelDisplay>))]
public enum ModelDisplay
{
    Mesh = 0,

    /// <summary>The collider's convex prisms, the shapes that collide.</summary>
    Prisms = 1,

    /// <summary>The minimum enclosing circle of each prism.</summary>
    BoundingCircles = 2,

    /// <summary>
    /// The minimum enclosing circles of each prism's slabs along its long side.
    /// </summary>
    CoveringCircles = 3,

    /// <summary>The maximum inscribed circle of each prism.</summary>
    InscribedCircles = 4
}
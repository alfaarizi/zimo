using System.Text.Json.Serialization;

namespace Zimo.Visualization;

/// <summary>Specifies what a box draws of its model.</summary>
[JsonConverter(typeof(JsonStringEnumConverter<ModelDisplayMode>))]
public enum ModelDisplayMode
{
    Mesh = 0,

    /// <summary>The collider's convex prisms, the shapes that collide.</summary>
    Prisms = 1,

    /// <summary>
    /// The boxes of the collider's tree, each the smallest around a node's prisms.
    /// </summary>
    BoundingBoxes = 2
}
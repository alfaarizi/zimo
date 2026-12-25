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
    /// The circles of the collider's tree, each the minimum enclosing circle of
    /// a node's prisms.
    /// </summary>
    BoundingCircles = 2
}
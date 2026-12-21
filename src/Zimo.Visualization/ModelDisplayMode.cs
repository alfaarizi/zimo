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
    BoundingCircles = 2,

    /// <summary>Obsolete. Boxes saved with it are dropped on load.</summary>
    CoveringCircles = 3,

    /// <summary>Obsolete. Boxes saved with it are dropped on load.</summary>
    InscribedCircles = 4,

    /// <summary>
    /// The landing gear on the ground, its track across the main gear, its
    /// wheelbase to the towed gear and how far a tug may turn that gear.
    /// </summary>
    LandingGear = 5
}
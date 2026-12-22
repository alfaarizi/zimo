using System.Text.Json.Serialization;

namespace Zimo.Planning.Vehicles;

/// <summary>Specifies the kinematic motion model of a tug.</summary>
/// <remarks>Named after Nav2's motion models.</remarks>
[JsonConverter(typeof(JsonStringEnumConverter<MotionModel>))]
public enum MotionModel
{
    /// <summary>
    /// Uses a steering-based model with a minimum turning radius. Cannot
    /// rotate in place.
    /// </summary>
    Ackermann = 0,

    /// <summary>
    /// Turns by varying wheel speeds, including rotation in place.
    /// </summary>
    DifferentialDrive = 1
}
namespace Zimo.Planning.Vehicles;

/// <summary>Specifies how a tug turns.</summary>
/// <remarks>Named after Nav2's motion models.</remarks>
public enum MotionModel
{
    /// <summary>
    /// Turns while moving, subject to a minimum turning radius.
    /// </summary>
    Ackermann = 0,

    /// <summary>Varies wheel speeds to turn, including in place.</summary>
    DifferentialDrive = 1
}
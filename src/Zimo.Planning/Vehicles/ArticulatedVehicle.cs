using System.Runtime.CompilerServices;
using Zimo.Core.Numerics;

namespace Zimo.Planning.Vehicles;

/// <summary>
/// Represents a tug coupled to an aircraft directly or by a towbar.
/// </summary>
/// <param name="TugInfo">The tug geometry and kinematic limits.</param>
/// <param name="AircraftInfo">
/// The aircraft geometry and towing angle limit.
/// </param>
/// <remarks>
/// Uses the tractor-trailer model from swept-path analysis and n-trailer kinematics.
/// </remarks>
public readonly record struct ArticulatedVehicle(
    TugInfo TugInfo,
    AircraftInfo AircraftInfo)
{
    // Direct field access avoids copying these structs through WebAssembly
    // property getters.
    public readonly TugInfo TugInfo = TugInfo;
    public readonly AircraftInfo AircraftInfo = AircraftInfo;

    /// <summary>
    /// Gets the maximum permitted hitch angle, in radians.
    /// </summary>
    /// <remarks>
    /// Uses the towbar angle limit when a towbar is present. Otherwise, uses the
    /// towing angle limit.
    /// </remarks>
    public double MaxHitchAngle
        => TugInfo.MaxTowbarAngle ?? AircraftInfo.MaxTowingAngle;

    /// <summary>
    /// Returns a copy with scaled steering and articulation limits.
    /// </summary>
    /// <param name="factor">The fraction of each limit to retain, in (0, 1].</param>
    /// <remarks>
    /// Reserves the remaining margin for a driver or controller. Based on MoveIt's
    /// velocity and acceleration scaling factors.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">
    /// A scaled limit is outside its valid range.
    /// </exception>
    internal ArticulatedVehicle ScaleLimits(double factor)
        => new(
            new(
                TugInfo.MotionModel,
                TugInfo.HitchOffset,
                TugInfo.Wheelbase,
                factor * TugInfo.MaxSteerAngle,
                TugInfo.TowbarLength,
                factor * TugInfo.MaxTowbarAngle),
            new(AircraftInfo.Wheelbase, factor * AircraftInfo.MaxTowingAngle));

    /// <summary>
    /// Aligns the tug hitch or towbar end with the towed gear while preserving
    /// the tug heading.
    /// </summary>
    /// <param name="tugPose">The initial pose of the tug's base link.</param>
    /// <param name="aircraftPose">
    /// The pose at the main gear center, facing the towed gear.
    /// </param>
    /// <returns>
    /// The coupled state with articulation angles in [-pi, pi] radians.
    /// </returns>
    /// <remarks>
    /// The aircraft stays fixed. If a towbar is present, it points from the
    /// towed gear toward the original hitch position. Use
    /// <see cref="GetAircraftPose"/> to recover the aircraft pose.
    /// </remarks>
    public ArticulatedVehicleState Connect(Pose2d tugPose, Pose2d aircraftPose)
    {
        // Starts at the aircraft's coupling point and follows the towbar to the tug.
        var heading = tugPose.Theta;
        var hitch = AircraftInfo.GetCouplingPoint(aircraftPose);
        if (TugInfo.TowbarLength is { } towbarLength)
        {
            var toHitch = TugInfo.GetHitch(tugPose) - hitch;
            heading = Math.Atan2(toHitch.Y, toHitch.X);
            var (sin, cos) = Math.SinCos(heading);
            hitch += towbarLength * new Point2d(cos, sin);
        }

        return new(
            tugPose with
            {
                X = hitch.X + TugInfo.HitchOffset * tugPose.CosTheta,
                Y = hitch.Y + TugInfo.HitchOffset * tugPose.SinTheta
            },
            Pose2d.NormalizeAngle(heading - aircraftPose.Theta),
            Pose2d.NormalizeAngle(tugPose.Theta - heading));
    }

    /// <summary>
    /// Tests whether the towing and applicable towbar angles are within their
    /// limits.
    /// </summary>
    /// <remarks>
    /// Normalizes angles to [-pi, pi] before comparison. <see cref="Propagate"/>
    /// does not enforce these limits. Based on MoveIt's RobotState::satisfiesBounds.
    /// </remarks>
    public bool AreArticulationAnglesWithinLimits(in ArticulatedVehicleState state)
        => AircraftInfo.IsTowingAngleWithinLimits(state.TowingAngle)
            && TugInfo.IsTowbarAngleWithinLimits(state.TowbarAngle);

    /// <summary>
    /// Advances the vehicle as close to a requested arc as its articulation limits
    /// allow.
    /// </summary>
    /// <param name="state">The initial vehicle state.</param>
    /// <param name="length">
    /// The signed distance traveled by the tug, in meters. Use zero to allow
    /// rotation in place.
    /// </param>
    /// <param name="turnAngle">
    /// The requested signed heading change, in radians.
    /// </param>
    /// <returns>The last state reached.</returns>
    /// <remarks>
    /// Changes the yaw rate to stay within the limits, and stops at the last valid
    /// state when no yaw rate does. Based on OMPL's
    /// <c>SpaceInformation::propagateWhileValid</c>.
    /// </remarks>
    public ArticulatedVehicleState PropagateWithinLimits(
        ArticulatedVehicleState state,
        double length,
        double turnAngle)
    {
        // Maximum integration steps, in meters and radians. The angular step
        // squared fits within LimitYawRate's margin to prevent tugs from sticking.
        const double MaxStepLength = 0.1;
        const double MaxStepAngle = 0.01;
        var stepCount = (int)Math.Ceiling(Math.Max(
            Math.Abs(length) / MaxStepLength,
            Math.Abs(turnAngle) / MaxStepAngle));
        var duration = 1.0 / stepCount;
        var isWithinLimits = AreArticulationAnglesWithinLimits(state);
        for (var stepIndex = 0; stepIndex < stepCount; stepIndex++)
        {
            if (LimitYawRate(state, duration, length, turnAngle) is not { } yawRate)
                break;

            var nextState = Propagate(
                state, duration, length, yawRate, yawRate, yawRate);
            var isNextWithinLimits = AreArticulationAnglesWithinLimits(nextState);
            if (isWithinLimits && !isNextWithinLimits)
                break;
            (state, isWithinLimits) = (nextState, isNextWithinLimits);
        }
        return state;
    }

    /// <summary>
    /// Clamps the commanded yaw rate using tug curvature and predicted
    /// articulation angles.
    /// </summary>
    /// <param name="state">The initial vehicle state.</param>
    /// <param name="duration">
    /// The positive integration interval, in seconds.
    /// </param>
    /// <param name="speed">The signed tug speed, in meters per second.</param>
    /// <param name="yawRate">
    /// The requested tug yaw rate, in radians per second.
    /// </param>
    /// <returns>
    /// The closest rate allowed by the prediction, or <see langword="null"/> if
    /// no rate qualifies.
    /// </returns>
    /// <remarks>
    /// The first-order prediction targets a margin inside each limit and allows
    /// existing violations only if they do not grow. Check the propagated state
    /// separately. Based on ros2_control's joint limiters.
    /// </remarks>
    internal double? LimitYawRate(
        in ArticulatedVehicleState state,
        double duration,
        double speed,
        double yawRate)
    {
        var maxYawRate = double.IsFinite(TugInfo.MaxCurvature)
            ? TugInfo.MaxCurvature * Math.Abs(speed)
            : double.PositiveInfinity;
        var (minimum, maximum) = (-maxYawRate, maxYawRate);
        var speedRates = ComputeAngleRates(
            state.TowingAngle, state.TowbarAngle, speed, 0);
        var unitYawRates = ComputeAngleRates(
            state.TowingAngle, state.TowbarAngle, 0, 1);
        Bound(
            state.TowingAngle,
            speedRates.TowingAngleRate,
            unitYawRates.TowingAngleRate,
            AircraftInfo.MaxTowingAngle);
        if (TugInfo.MaxTowbarAngle is { } maxTowbarAngle)
            Bound(
                state.TowbarAngle,
                speedRates.TowbarAngleRate,
                unitYawRates.TowbarAngleRate,
                maxTowbarAngle);
        return minimum <= maximum ? Math.Clamp(yawRate, minimum, maximum) : null;

        // Restricts the feasible yaw rate interval using the articulation angle's
        // first-order prediction.
        void Bound(
            double angle,
            double speedRate,
            double unitYawRate,
            double maxAngle)
        {
            // A limit of pi permits every normalized angle.
            if (maxAngle >= Math.PI)
                return;

            // Margin below the articulation angle limit, in radians, to account
            // for second-order integration error.
            const double LimitMargin = 1e-4;
            angle = Pose2d.NormalizeAngle(angle);
            var limit = maxAngle - LimitMargin;
            var low = (Math.Min(-limit, angle) - angle) / duration - speedRate;
            var high = (Math.Max(limit, angle) - angle) / duration - speedRate;
            if (unitYawRate == 0)
            {
                if (low > 0 || high < 0)
                    (minimum, maximum) = (1, 0);
                return;
            }
            var (fromLow, fromHigh) = (low / unitYawRate, high / unitYawRate);
            minimum = Math.Max(minimum, Math.Min(fromLow, fromHigh));
            maximum = Math.Min(maximum, Math.Max(fromLow, fromHigh));
        }
    }

    /// <summary>
    /// Advances the state at constant tug speed using three yaw rate samples.
    /// </summary>
    /// <param name="state">The initial vehicle state.</param>
    /// <param name="duration">
    /// The integration interval, in seconds for time-based motion.
    /// </param>
    /// <param name="speed">The signed tug speed, in meters per second.</param>
    /// <param name="startYawRate">
    /// The initial yaw rate, in radians per second.
    /// </param>
    /// <param name="middleYawRate">
    /// The midpoint yaw rate, in radians per second.
    /// </param>
    /// <param name="endYawRate">
    /// The final yaw rate, in radians per second.
    /// </param>
    /// <returns>The final state without limit or collision checks.</returns>
    /// <remarks>
    /// Integrates the quadratic yaw rate analytically for heading, uses
    /// Simpson's rule for position, and applies fourth-order Runge-Kutta (RK4)
    /// to articulation angles. At unit speed, duration represents travel
    /// distance and yaw rate represents curvature. At zero speed and unit yaw
    /// rate, duration represents rotation in radians. Named after OMPL's state
    /// propagator.
    /// </remarks>
    internal ArticulatedVehicleState Propagate(
        in ArticulatedVehicleState state,
        double duration,
        double speed,
        double startYawRate,
        double middleYawRate,
        double endYawRate)
    {
        var (towingAngle, towbarAngle) = (state.TowingAngle, state.TowbarAngle);
        var halfDuration = duration / 2;
        var sixthDuration = duration / 6;
        var k1 = ComputeAngleRates(towingAngle, towbarAngle, speed, startYawRate);
        var k2 = ComputeAngleRates(
            towingAngle + halfDuration * k1.TowingAngleRate,
            towbarAngle + halfDuration * k1.TowbarAngleRate,
            speed,
            middleYawRate);
        var k3 = ComputeAngleRates(
            towingAngle + halfDuration * k2.TowingAngleRate,
            towbarAngle + halfDuration * k2.TowbarAngleRate,
            speed,
            middleYawRate);
        var k4 = ComputeAngleRates(
            towingAngle + duration * k3.TowingAngleRate,
            towbarAngle + duration * k3.TowbarAngleRate,
            speed,
            endYawRate);
        return new(
            state.TugPose.MoveAlongCurve(
                duration, speed, startYawRate, middleYawRate, endYawRate),
            towingAngle + sixthDuration
                * (k1.TowingAngleRate
                    + 2 * (k2.TowingAngleRate + k3.TowingAngleRate)
                    + k4.TowingAngleRate),
            towbarAngle + sixthDuration
                * (k1.TowbarAngleRate
                    + 2 * (k2.TowbarAngleRate + k3.TowbarAngleRate)
                    + k4.TowbarAngleRate));
    }

    /// <summary>
    /// Returns the pose at the main gear center, facing the towed gear.
    /// </summary>
    public Pose2d GetAircraftPose(in ArticulatedVehicleState state)
    {
        var towedGear = TugInfo.GetCouplingPoint(state.TugPose, state.TowbarAngle);
        var aircraftPose = new Pose2d(
            0,
            0,
            state.TugPose.Theta - state.TowbarAngle - state.TowingAngle);
        return aircraftPose with
        {
            X = towedGear.X - AircraftInfo.Wheelbase * aircraftPose.CosTheta,
            Y = towedGear.Y - AircraftInfo.Wheelbase * aircraftPose.SinTheta
        };
    }

    /// <summary>
    /// Returns the steady state of a constant-curvature turn, with the tug at the
    /// origin.
    /// </summary>
    /// <param name="towingAngle">
    /// The towing angle to maintain, in radians.
    /// </param>
    internal ArticulatedVehicleState GetSteadyState(double towingAngle)
    {
        if (TugInfo.TowbarLength is not { } towbarLength)
            return new(default, towingAngle);

        // Gives the tug, towbar and aircraft a common instantaneous center of
        // rotation.
        var lateralOffset = towbarLength * Math.Sin(towingAngle);
        return new(
            default,
            towingAngle,
            Math.Atan2(lateralOffset, AircraftInfo.Wheelbase) + Math.Asin(
                TugInfo.HitchOffset * Math.Sin(towingAngle)
                    / double.Hypot(lateralOffset, AircraftInfo.Wheelbase)));
    }

    /// <summary>
    /// Returns the articulation angle at the tug's hitch, in radians.
    /// </summary>
    /// <param name="state">The articulated vehicle state.</param>
    /// <remarks>
    /// Returns the towbar angle when a towbar is present, or the towing angle
    /// for direct coupling.
    /// </remarks>
    public double GetHitchAngle(in ArticulatedVehicleState state)
        => TugInfo.TowbarLength is null ? state.TowingAngle : state.TowbarAngle;

    // Computes articulation angle rates without lateral slip at the towed axles.
    // Based on Altafini's n-trailer model with Michałek's off-axle hitches.
    private (double TowingAngleRate, double TowbarAngleRate) ComputeAngleRates(
        double towingAngle,
        double towbarAngle,
        double speed,
        double yawRate)
    {
        if (TugInfo.TowbarLength is not { } towbarLength)
            return (ComputeHitchAngleRate(towingAngle, speed, yawRate), 0);

        // With a towbar, the aircraft follows the towbar's motion at the towed gear.
        var (towbarSpeed, towbarYawRate) = ComputeTowedVelocity(
            speed, yawRate, TugInfo.HitchOffset, towbarLength, towbarAngle);
        var (_, aircraftYawRate) = ComputeTowedVelocity(
            towbarSpeed,
            towbarYawRate,
            hitchOffset: 0,
            AircraftInfo.Wheelbase,
            towingAngle);
        return (towbarYawRate - aircraftYawRate, yawRate - towbarYawRate);

        // Computes the towed axle speed and yaw rate from the leading unit's motion.
        // The hitch offset is positive behind the leading axle.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        static (double Speed, double YawRate) ComputeTowedVelocity(
            double speed,
            double yawRate,
            double hitchOffset,
            double towedLength,
            double articulationAngle)
        {
            var (sin, cos) = Math.SinCos(articulationAngle);
            return (
                speed * cos + hitchOffset * yawRate * sin,
                (speed * sin - hitchOffset * yawRate * cos) / towedLength);
        }
    }

    /// <summary>
    /// Computes the hitch angle rate, in radians per second, from the tug's speed
    /// and yaw rate.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal double ComputeHitchAngleRate(
        double hitchAngle,
        double speed,
        double yawRate)
    {
        var towedLength = TugInfo.TowbarLength ?? AircraftInfo.Wheelbase;
        var (sin, cos) = Math.SinCos(hitchAngle);
        return (yawRate * (towedLength + TugInfo.HitchOffset * cos) - speed * sin)
            / towedLength;
    }

    /// <summary>
    /// Computes the tug yaw rate required to achieve the specified hitch angle rate.
    /// </summary>
    /// <remarks>
    /// At unit speed, the yaw rate equals the curvature of the tug's path.
    /// </remarks>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal double ComputeYawRate(
        double hitchAngle,
        double speed,
        double hitchAngleRate)
    {
        var towedLength = TugInfo.TowbarLength ?? AircraftInfo.Wheelbase;
        return (towedLength * hitchAngleRate + speed * Math.Sin(hitchAngle))
            / (towedLength + TugInfo.HitchOffset * Math.Cos(hitchAngle));
    }
}